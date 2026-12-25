use super::*;
use chrono::DateTime;
use dm_core::{PacketMeta, EVERYONE};

struct Clear;
impl World for Clear {
    fn ground(&self, _: f64, _: f64) -> f64 {
        0.0
    }
    fn obstruction_db(&self, _: Vec3, _: Vec3, _: f64) -> f64 {
        0.0
    }
    fn inside_building(&self, _: Vec3) -> bool {
        false
    }
    fn sky_blocked(&self, _: Vec3, _: Vec3) -> bool {
        false
    }
}
struct Roofed;
impl World for Roofed {
    fn ground(&self, _: f64, _: f64) -> f64 {
        0.0
    }
    fn obstruction_db(&self, _: Vec3, _: Vec3, _: f64) -> f64 {
        0.0
    }
    fn inside_building(&self, _: Vec3) -> bool {
        true
    }
    fn sky_blocked(&self, _: Vec3, _: Vec3) -> bool {
        true
    }
}

fn against_skyfield(text: &str) {
    let site = Geo { lat_deg: -35.363262, lon_deg: 149.165237, alt_m: 584.0 };
    let mut n = 0;
    for line in include_str!("../testdata/skyfield.csv").lines().skip(1) {
        let f: Vec<&str> = line.split(',').collect();
        let mut sky = Sky::from_text(text).unwrap();
        sky.start = DateTime::parse_from_rfc3339(f[1]).unwrap().naive_utc();
        let i = (0..sky.len()).find(|&i| sky.name(i) == f[0]).unwrap();
        let (range, up) = look(site, sky.positions(0)[i].unwrap());
        let (want_up, want_km): (f64, f64) = (f[2].parse().unwrap(), f[3].parse().unwrap());
        assert!((up - want_up).abs() < 0.05, "{line}: elevation {up}");
        assert!((range / 1000.0 - want_km).abs() < 1.0, "{line}: range {range}");
        n += 1;
    }
    assert!(n >= 10);
}

/// Compared with Skyfield, an independent satellite tracker (see scripts/satellite_check.py).
#[test]
fn both_formats_match_skyfield() {
    against_skyfield(include_str!("../testdata/check.tle"));
    against_skyfield(include_str!("../testdata/check.csv"));
}

fn links(extra: &str) -> OrbitLinks {
    links_in(extra, Arc::new(Clear))
}
fn links_in(extra: &str, w: Arc<dyn World>) -> OrbitLinks {
    let text = format!("schema=1\n[[vehicles]]\nkind='path'\ncount=2\nroute=[[1,1,9]]\n[satellite]\nenabled=true\n{extra}");
    OrbitLinks::new(&Loaded { scenario: dm_config::parse(&text, &[]).unwrap(), dir: ".".into() }, w).unwrap()
}
fn nodes(on: bool) -> [NodeState; 3] {
    [0, 1, 2].map(|id| NodeState { id, pos: Vec3::ZERO, vel: Vec3::ZERO, antenna: v3(0.0, 0.0, -1.0), radio_on: true, satellite_on: on, jam_dbm: dm_core::NO_JAMMING })
}
fn go(s: &mut OrbitLinks, until: Time, send: &[PacketMeta]) -> Traffic {
    s.advance(&Step { until, nodes: &nodes(true), send, blocked: &[] }).unwrap()
}
fn packet(id: u64, src: NodeId, dst: NodeId, bytes: u16, sent: Time) -> PacketMeta {
    assert_ne!(dst, EVERYONE);
    PacketMeta { id, src, dst, bytes, sent }
}

#[test]
fn delay_is_distance_over_light_speed() {
    let mut s = links("loss = 0.0\nprocessing_ms = 0.0");
    go(&mut s, 1, &[]);
    let v = s.view(1).expect("a dense constellation always has cover");
    // Up and down at 550 km: from 3.7 ms overhead to about 7.6 ms at 25 degrees.
    assert!(v.delay_ms > 3.6 && v.delay_ms < 7.8, "{v:?}");
    assert!(go(&mut s, 2_000_000, &[packet(9, 1, 0, 125, 1)]).delivered.is_empty());
    let d = go(&mut s, 20_000_000, &[]).delivered;
    let want = 1.0 + v.delay_ms; // 125 bytes at 1000 kbit/s takes 1 ms
    assert!((d[0].at as f64 / 1e6 - want).abs() < 0.01);
}
#[test]
fn drone_to_drone_takes_two_trips() {
    let mut s = links("loss = 0.0");
    go(&mut s, 1, &[]);
    let v = s.view(1).unwrap().delay_ms;
    let d = go(&mut s, SECOND / 4, &[packet(1, 1, 0, 125, 1), packet(2, 1, 2, 125, 1)]).delivered;
    assert!(d[1].id == 2 && d[1].to == 2 && d[1].at as f64 / 1e6 > 2.0 * v);
}
#[test]
fn switched_off_or_covered_means_lost() {
    let mut s = links("");
    go(&mut s, 1, &[]);
    let step = Step { until: SECOND, nodes: &nodes(false), send: &[packet(9, 1, 0, 125, 1)], blocked: &[] };
    let t = s.advance(&step).unwrap();
    assert!(t.delivered.is_empty() && t.lost[0].reason == Reason::NoSatellite && s.view(1).is_none());
    let mut s = links_in("", Arc::new(Roofed));
    go(&mut s, 1, &[]);
    assert!(s.view(1).is_none());
}
#[test]
fn sparse_constellation_has_gaps() {
    let mut s = links("[satellite.constellation]\nplanes = 2\nsatellites_per_plane = 2");
    let seen = (0..200).filter(|i| {
        go(&mut s, i * 30 * SECOND, &[]);
        s.view(1).is_some()
    });
    assert!(seen.count() < 60);
}

/// Average delay in ms by position within the 15 s cycle, for regular small packets.
#[test]
fn starlink_shows_its_fifteen_second_pattern() {
    let mut s = links("system = 'starlink'\nstart_utc = '2026-12-24T12:00:00Z'");
    let (mut near, mut calm, mut sent) = (vec![], vec![], HashMap::new());
    let mut changes = vec![];
    for i in 1..60_000u64 {
        let t = i * 5_000_000;
        sent.insert(i, t);
        for d in go(&mut s, t, &[packet(i, 1, 0, 100, t)]).delivered {
            let ms = (d.at - sent[&d.id]) as f64 / 1e6;
            // Changes fall at 12, 27, 42 and 57 s past the minute.
            let into = (secs(sent[&d.id]) - 12.0).rem_euclid(15.0);
            if into < 0.14 { near.push(ms) } else if into > 1.0 && into < 14.0 { calm.push(ms) }
        }
        changes.extend(s.take_changes());
    }
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    assert!(mean(&near) > mean(&calm) + 15.0, "{} {}", mean(&near), mean(&calm));
    // One way; a round trip is twice this, and should be about 35 to 50 ms.
    assert!((17.5..25.0).contains(&mean(&calm)), "{}", mean(&calm));
    let on_time = changes.iter().filter(|c| c.1 == 1 && c.0 > SECOND).filter(|c| (secs(c.0) - 12.0).rem_euclid(15.0) < 0.01).count();
    assert!(on_time >= 10, "{on_time}");
}
#[test]
fn iridium_reaches_a_distant_gateway() {
    // Gateway in Arizona, drones in Australia.
    let far = "system = 'iridium'\nprocessing_ms = 0.0\ngateway = [33.4, -111.9]\n";
    let mut s = links(far);
    let mut delays = vec![];
    let mut seen = 0;
    for i in 0..120 {
        go(&mut s, i * 60 * SECOND, &[]);
        if let Some(v) = s.view(1) {
            seen += 1;
            delays.push(v.delay_ms);
        }
    }
    assert!(seen >= 118, "Iridium covers the whole Earth, but only {seen} of 120 had service");
    // About 12,900 km over the ground: 43 ms at light speed in a straight line.
    let mean = delays.iter().sum::<f64>() / delays.len() as f64;
    assert!((47.0..85.0).contains(&mean), "{mean}");
    let mut s = links(&format!("{far}cross_links = false"));
    go(&mut s, 1, &[]);
    assert!(s.view(1).is_none());
}
#[test]
fn iridium_passes_last_minutes() {
    let mut s = links("system = 'iridium'");
    for i in 0..7200 {
        go(&mut s, i * SECOND, &[]);
    }
    let n = s.take_changes().iter().filter(|c| c.1 == 1 && c.2 != "none").count();
    let minutes = 120.0 / n as f64;
    assert!((3.0..9.5).contains(&minutes), "a new satellite every {minutes:.1} minutes");
}
#[test]
fn congestion_delays_then_drops() {
    let run = |offered_kbps: f64| {
        let mut s = links("loss = 0.0\nrate_kbps = 100000.0\n[satellite.congestion]\ncapacity_kbps = 2000.0\nbackground_load = 0.5\nqueue_kb = 32.0");
        let every = (1000.0 * 8.0 / offered_kbps * 1e6) as Time;
        let (mut got, mut late, mut lost) = (0, 0.0, 0);
        for i in 1..3000u64 {
            let t = go(&mut s, i * every, &[packet(i, 1, 0, 1000, i * every)]);
            got += t.delivered.len();
            late += t.delivered.iter().map(|d| (d.at - d.id * every) as f64 / 1e6).sum::<f64>();
            lost += t.lost.iter().filter(|l| l.reason == Reason::QueueFull).count();
        }
        (late / got as f64, lost)
    };
    // 1000 kbit/s is free for us.
    let (light, over) = (run(300.0), run(1500.0));
    assert!(light.1 == 0 && light.0 < 40.0, "{light:?}");
    assert!(over.0 > 200.0 && over.1 > 500, "{over:?}");
}
#[test]
fn rain_matters_only_at_high_frequency() {
    assert_eq!(rain_factor(0.0, 12.0, 40.0), 1.0);
    assert_eq!(rain_factor(50.0, 1.6, 40.0), 1.0);
    let (light, heavy) = (rain_factor(5.0, 12.0, 40.0), rain_factor(50.0, 12.0, 40.0));
    assert!(light > 0.9 && light < 1.0 && heavy < 0.5, "{light} {heavy}");
}
#[test]
fn reads_six_digit_catalogue_numbers_and_ages_data() {
    let text = include_str!("../testdata/check.csv").replace(",25544,", ",125544,");
    let mut sky = Sky::from_text(&text).unwrap();
    assert_eq!(sky.len(), 2);
    sky.start += chrono::TimeDelta::days(30);
    assert!(sky.data_age_days() > 20.0);
}
