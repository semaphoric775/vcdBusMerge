use std::collections::{HashMap, HashSet};
use std::env;
use std::fs::File;
use std::io::{BufReader, BufWriter, Write};
use vcd::{Command, IdCode, ReferenceIndex, ScopeItem, Value, VarType, Writer};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = env::args().collect();
    if args.len() != 3 {
        eprintln!("Usage: {} <input.vcd> <output.vcd>", args[0]);
        std::process::exit(1);
    }
    let reader = BufReader::new(File::open(&args[1])?);
    let writer = BufWriter::new(File::create(&args[2])?);
    merge(reader, writer)
}

// A group of 1-bit signals that share a base name and scope, to be merged into one bus.
struct Bus {
    var_type: VarType,
    base_name: String,
    // (bit_index, original IdCode), sorted MSB-first
    bits: Vec<(i32, IdCode)>,
}

impl Bus {
    fn width(&self) -> u32 {
        self.bits.len() as u32
    }
    fn msb(&self) -> i32 {
        self.bits[0].0
    }
    fn lsb(&self) -> i32 {
        self.bits.last().unwrap().0
    }
}

// Scan scope tree for signals with BitSelect indices, grouping by (scope_path, base_name).
fn scan(
    items: &[ScopeItem],
    scope: &mut Vec<String>,
    out: &mut HashMap<(String, String), Vec<(i32, IdCode, VarType)>>,
) {
    for item in items {
        match item {
            ScopeItem::Var(v) => {
                if let Some(ReferenceIndex::BitSelect(idx)) = v.index {
                    out.entry((scope.join("\0"), v.reference.clone()))
                        .or_default()
                        .push((idx, v.code, v.var_type));
                }
            }
            ScopeItem::Scope(s) => {
                scope.push(s.identifier.clone());
                scan(&s.items, scope, out);
                scope.pop();
            }
            _ => {}
        }
    }
}

// Walk scope tree, writing merged buses in place of their constituent signals.
fn write_header<W: Write>(
    items: &[ScopeItem],
    scope: &mut Vec<String>,
    buses: &HashMap<(String, String), Bus>,
    written: &mut HashSet<(String, String)>,
    bus_out: &mut HashMap<(String, String), IdCode>,
    direct_out: &mut HashMap<IdCode, IdCode>,
    w: &mut Writer<W>,
) -> std::io::Result<()> {
    for item in items {
        match item {
            ScopeItem::Var(v) => {
                let bus_key = match v.index {
                    Some(ReferenceIndex::BitSelect(_)) => {
                        Some((scope.join("\0"), v.reference.clone()))
                    }
                    _ => None,
                };

                match bus_key.and_then(|k| buses.contains_key(&k).then_some(k)) {
                    Some(key) => {
                        if written.insert(key.clone()) {
                            let bus = &buses[&key];
                            let id = w.add_var(
                                bus.var_type,
                                bus.width(),
                                &bus.base_name,
                                Some(ReferenceIndex::Range(bus.msb(), bus.lsb())),
                            )?;
                            bus_out.insert(key, id);
                        }
                        // Remaining bits in this group are skipped.
                    }
                    None => {
                        // Not part of a bus (singleton or non-indexed signal).
                        let id = w.add_var(v.var_type, v.size, &v.reference, v.index)?;
                        direct_out.insert(v.code, id);
                    }
                }
            }
            ScopeItem::Scope(s) => {
                w.add_module(&s.identifier)?;
                scope.push(s.identifier.clone());
                write_header(&s.items, scope, buses, written, bus_out, direct_out, w)?;
                scope.pop();
                w.upscope()?;
            }
            _ => {}
        }
    }
    Ok(())
}

fn merge<R: std::io::Read, W: Write>(
    reader: BufReader<R>,
    writer: BufWriter<W>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut parser = vcd::Parser::new(reader);
    let header = parser.parse_header()?;

    // Collect candidate bus groups.
    let mut candidates: HashMap<(String, String), Vec<(i32, IdCode, VarType)>> = HashMap::new();
    scan(&header.items, &mut vec![], &mut candidates);

    // Keep only groups with >= 2 bits; sort MSB-first.
    let buses: HashMap<(String, String), Bus> = candidates
        .into_iter()
        .filter(|(_, bits)| bits.len() >= 2)
        .map(|(key, mut bits)| {
            bits.sort_by(|a, b| b.0.cmp(&a.0));
            let var_type = bits[0].2;
            let base_name = key.1.clone();
            let bus = Bus {
                var_type,
                base_name,
                bits: bits.into_iter().map(|(idx, code, _)| (idx, code)).collect(),
            };
            (key, bus)
        })
        .collect();

    // orig_id -> (bus_key, position in current[] where 0 = MSB)
    let mut code_to_bus: HashMap<IdCode, ((String, String), usize)> = HashMap::new();
    for (key, bus) in &buses {
        for (pos, (_, code)) in bus.bits.iter().enumerate() {
            code_to_bus.insert(*code, (key.clone(), pos));
        }
    }

    // Write header.
    let mut w = Writer::new(writer);
    if let Some((n, unit)) = header.timescale {
        w.timescale(n, unit)?;
    }
    if let Some(ref s) = header.date {
        w.date(s)?;
    }
    if let Some(ref s) = header.version {
        w.version(s)?;
    }

    let mut bus_out: HashMap<(String, String), IdCode> = HashMap::new();
    let mut direct_out: HashMap<IdCode, IdCode> = HashMap::new();
    write_header(
        &header.items,
        &mut vec![],
        &buses,
        &mut HashSet::new(),
        &mut bus_out,
        &mut direct_out,
        &mut w,
    )?;
    w.enddefinitions()?;

    // Current bit values for each bus, indexed [0..width) where 0 = MSB.
    let mut current: HashMap<(String, String), Vec<Value>> = buses
        .iter()
        .map(|(key, bus)| (key.clone(), vec![Value::X; bus.width() as usize]))
        .collect();

    // Replay value changes.
    for command in parser {
        match command? {
            Command::Timestamp(t) => w.timestamp(t)?,
            Command::Begin(sim) => w.begin(sim)?,
            Command::End(_) => w.end()?,
            Command::ChangeScalar(orig, val) => {
                if let Some((key, pos)) = code_to_bus.get(&orig) {
                    let vals = current.get_mut(key).unwrap();
                    vals[*pos] = val;
                    w.change_vector(bus_out[key], vals.iter().copied())?;
                } else if let Some(&out) = direct_out.get(&orig) {
                    w.change_scalar(out, val)?;
                }
            }
            Command::ChangeVector(orig, vals) => {
                if let Some(&out) = direct_out.get(&orig) {
                    w.change_vector(out, &vals)?;
                }
            }
            Command::ChangeReal(orig, val) => {
                if let Some(&out) = direct_out.get(&orig) {
                    w.change_real(out, val)?;
                }
            }
            Command::ChangeString(orig, val) => {
                if let Some(&out) = direct_out.get(&orig) {
                    w.change_string(out, &val)?;
                }
            }
            _ => {}
        }
    }

    Ok(())
}
