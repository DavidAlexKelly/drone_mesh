//! Rebuilds the pictures of a finished run from its result files.
use crate::{worth_marking, Artist, Board, HZ};
use anyhow::{Context, Result};
use dm_core::math::{v3, Quat};
use dm_core::{from_secs, NodeId, VehicleState};
use std::collections::BTreeMap;
use std::path::Path;

/// Splits a line of CSV, allowing for quoted cells.
fn cells(line: &str) -> Vec<String> {
    let (mut out, mut quoted) = (vec![String::new()], false);
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '"' if quoted && chars.peek() == Some(&'"') => {
                chars.next();
                out.last_mut().unwrap().push('"');
            }
            '"' => quoted = !quoted,
            ',' if !quoted => out.push(String::new()),
            c => out.last_mut().unwrap().push(c),
        }
    }
    out
}

struct Table {
    names: Vec<String>,
    rows: Vec<Vec<String>>,
}

impl Table {
    fn read(p: &Path) -> Result<Table> {
        let text = std::fs::read_to_string(p).with_context(|| format!("cannot read {}", p.display()))?;
        let mut lines = text.lines();
        let names = cells(lines.next().unwrap_or(""));
        Ok(Table { names, rows: lines.map(cells).collect() })
    }
    fn at(&self, name: &str) -> Option<usize> {
        self.names.iter().position(|n| n == name)
    }
}

/// Whether it arrived, by what, where from (or where it was lost), through whom, where to, and ms.
type Sent = (bool, String, NodeId, Vec<NodeId>, NodeId, f64);

/// Loads a finished run. One that was recorded with `--view` also shows satellites.
pub fn load(dir: &Path, board: &Board) -> Result<()> {
    let read = |n: &str| std::fs::read_to_string(dir.join(n)).unwrap_or_default();
    let summary: serde_json::Value = serde_json::from_str(&read("summary.json")).with_context(|| format!("{} does not hold a finished run", dir.display()))?;
    let kept = read("view.jsonl");
    if let Some((about, rest)) = kept.split_once('\n') {
        board.start(about.into(), read("map.json"));
        rest.lines().for_each(|l| board.add(l));
        board.finish();
        return Ok(());
    }
    let ground = &summary["ground_position"];
    let about = serde_json::json!({
        "name": summary["scenario"], "seed": summary["seed"], "drones": summary["drones"].as_array().map_or(0, Vec::len),
        "ground": [ground[0], ground[1], 2.0], "satellites": false,
    });
    board.start(about.to_string(), read("map.json"));

    let num = |v: &str| v.parse::<f64>().unwrap_or(0.0);
    let key = |t: f64| (t * HZ).floor() as i64;
    // Packets and events by picture.
    let mut packets: BTreeMap<i64, Vec<Sent>> = BTreeMap::new();
    if let Ok(t) = Table::read(&dir.join("packets.csv")) {
        let at = |n: &str| t.at(n);
        if let (Some(sent), Some(from), Some(to), Some(link), Some(result), Some(ms), Some(relays)) =
            (at("sent_s"), at("from"), at("to"), at("link"), at("result"), at("latency_ms"), at("relays"))
        {
            let lost_at = at("lost_at");
            for r in &t.rows {
                let Ok(dst) = r[to].parse::<NodeId>() else { continue };
                let src = num(&r[from]) as NodeId;
                let list: Vec<NodeId> = r[relays].split('>').filter_map(|x| x.parse().ok()).collect();
                let (good, late) = (r[result] == "delivered", num(&r[ms]));
                if !good && r[result] != "lost" {
                    continue;
                }
                let place = lost_at.and_then(|i| r.get(i)).and_then(|v| v.parse().ok()).unwrap_or(src);
                packets.entry(key(num(&r[sent]) + late / 1000.0)).or_default().push((good, r[link].clone(), if good { src } else { place }, list, dst, late));
            }
        }
    }
    let mut events: BTreeMap<i64, Vec<(f64, NodeId, String, String)>> = BTreeMap::new();
    for r in Table::read(&dir.join("events.csv"))?.rows.iter().filter(|r| r.len() >= 4) {
        if worth_marking(&r[2], &r[3]) {
            events.entry(key(num(&r[0]).max(0.0))).or_default().push((num(&r[0]).max(0.0), num(&r[1]) as NodeId, r[2].clone(), r[3].clone()));
        }
    }
    let t = Table::read(&dir.join("trajectory.csv"))?;
    let mut moments: BTreeMap<i64, Vec<&Vec<String>>> = BTreeMap::new();
    for r in t.rows.iter().filter(|r| r.len() >= 12) {
        moments.entry((num(&r[0]) * 1000.0).round() as i64).or_default().push(r);
    }
    let crashed: BTreeMap<NodeId, f64> =
        events.values().flatten().filter(|e| e.2 == "crashed").map(|e| (e.1, e.0)).collect();
    let mut artist = Artist::default();
    let (mut packets, mut events) = (packets.into_iter().peekable(), events.into_iter().peekable());
    for (ms, rows) in moments {
        let time = ms as f64 / 1000.0;
        while packets.peek().is_some_and(|p| p.0 <= key(time)) {
            for (good, link, src, relays, dst, late) in packets.next().unwrap().1 {
                let link: &'static str = if link == "mesh" { "mesh" } else { "satellite" };
                if good { artist.delivered(link, src, &relays, dst, late) } else if link == "mesh" { artist.lost(src, dst) }
            }
        }
        while events.peek().is_some_and(|e| e.0 <= key(time)) {
            for (t, n, kind, text) in events.next().unwrap().1 {
                artist.note(t, n, &kind, &text);
            }
        }
        let drones: Vec<(VehicleState, bool)> = rows
            .iter()
            .map(|r| {
                let v = |i: usize| num(&r[i]);
                let s = VehicleState {
                    pos: v3(v(2), v(3), -v(4)),
                    vel: v3(v(5), 0.0, 0.0),
                    attitude: Quat::from_euler(v(6).to_radians(), v(7).to_radians(), v(8).to_radians()),
                    battery_v: v(9),
                    battery_used_ah: 0.0,
                    armed: r[10] == "1",
                    mode: v(11) as u32,
                };
                (s, crashed.get(&(v(1) as NodeId)).is_some_and(|c| *c <= time))
            })
            .collect();
        board.add(&artist.draw(from_secs(time), &drones, None));
    }
    board.finish();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn quoted_cells() {
        assert_eq!(cells(r#"1,"a, ""b""",,c"#), ["1", "a, \"b\"", "", "c"]);
    }
}
