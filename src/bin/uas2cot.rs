//! uas2cot: drone telemetry files or streams to Cursor on Target.
//!
//! ```text
//! uas2cot klv  <file.klv>   MISB ST 0601 KLV stream (ffmpeg -i in.ts -map 0:d -c copy -f data file.klv)
//! uas2cot tlog <file.tlog>  MAVLink telemetry log (QGroundControl, Mission Planner, MAVProxy)
//! uas2cot pcap <file.pcap>  Wi-Fi monitor-mode capture with Remote ID beacons / NAN (radiotap or 802.11)
//! uas2cot mavlink-udp <bind addr>   live MAVLink over UDP, for example 0.0.0.0:14550
//!
//! Built with the `mavlink-m` feature, `tlog` and `mavlink-udp` also turn
//! MAVLink-M (military.xml) PARTICIPANT_POSITION friendly position reports
//! into CoT. Target, track, fires and engagement messages are dropped.
//!
//! options:
//!   --udp <addr>       send each event as a UDP datagram (239.2.3.1:6969 is the TAK SA multicast group)
//!   --tcp <addr>       send to a TAK Server TCP streaming input, for example takserver:8087
//!   --tls <addr>       (feature tls) send to a TAK Server TLS input, for example takserver:8089,
//!                      with --ca ca.pem --cert user.pem --key user.key [--tls-any-name]
//!   --uid <uid>        platform UID for KLV input
//!   --video <url>      video URL to attach to the KLV platform
//!   --affiliation <c>  u, n, f, a, s or h (defaults: f for KLV and MAVLink, u for Remote ID)
//!   --realtime         replay files at their recorded pace
//!   --friendly <id>    Remote ID: this Basic ID or Operator ID is one of yours (repeatable);
//!                      drawn friendly unless its verdict is spoofed or suspicious
//!   --spoofed-as <c>   Remote ID: affiliation for a spoofed verdict (default s, suspect)
//!   --suspicious-as <c> Remote ID: affiliation for a suspicious verdict (default unchanged)
//!   --picture          Remote ID: enrich each aircraft marker with a plain-language headline
//!                      (model identity, trust verdict, launch point) and join its takeoff
//!                      point to the aircraft with a link
//! ```
//!
//! Remote ID ground markers say what the broadcast position is: a takeoff
//! point gets its own `rid-takeoff-<id>` marker, not an operator marker.
//!
//! Without `--udp` or `--tcp` the events are printed, one XML document per line.

use std::io::{self, Write};
use std::time::Duration;
use uas_cot::net::{TcpSender, UdpSender};
use uas_cot::{fmv, mavlink, rid, Event};

enum Sink {
    Stdout(io::Stdout),
    Udp(UdpSender),
    Tcp(TcpSender),
    #[cfg(feature = "tls")]
    Tls(Box<uas_cot::net::TlsSender>),
}

impl Sink {
    fn send(&mut self, e: &Event) -> io::Result<()> {
        match self {
            Sink::Stdout(o) => writeln!(o.lock(), "{}", e.to_xml()),
            Sink::Udp(u) => u.send(e),
            Sink::Tcp(t) => t.send(e),
            #[cfg(feature = "tls")]
            Sink::Tls(t) => t.send(e),
        }
    }

    #[cfg_attr(not(feature = "pro"), allow(dead_code))]
    fn send_xml(&mut self, xml: &str) -> io::Result<()> {
        match self {
            Sink::Stdout(o) => writeln!(o.lock(), "{xml}"),
            Sink::Udp(u) => u.send_xml(xml),
            Sink::Tcp(t) => t.send_xml(xml),
            #[cfg(feature = "tls")]
            Sink::Tls(t) => t.send_xml(xml),
        }
    }
}

struct Args {
    mode: String,
    input: String,
    sink: Sink,
    uid: Option<String>,
    video: Option<String>,
    affiliation: Option<char>,
    realtime: bool,
    rules: rid::AffiliationRules,
    picture: bool,
    #[cfg_attr(not(feature = "pro"), allow(dead_code))]
    pro_receiver: Option<String>,
    #[cfg_attr(not(feature = "pro"), allow(dead_code))]
    pro_lat: Option<f64>,
    #[cfg_attr(not(feature = "pro"), allow(dead_code))]
    pro_lon: Option<f64>,
    #[cfg_attr(not(feature = "pro"), allow(dead_code))]
    pro_min_risk: u32,
}

fn usage() -> ! {
    eprintln!("usage: uas2cot <klv|tlog|pcap|mavlink-udp|pro|pro-feed> <input> [--udp addr | --tcp addr | --tls addr --ca f --cert f --key f [--tls-any-name]] [--uid uid] [--video url] [--affiliation c] [--friendly id]... [--spoofed-as c] [--suspicious-as c] [--picture] [--realtime]");
    eprintln!("  pro <capture>   (feature pro, TUAS_KEY) send the capture to UAS Pro and forward its risk-typed CoT;");
    eprintln!("                  options --receiver id --lat deg --lon deg");
    eprintln!("  pro-feed <secs> (feature pro, TUAS_KEY) poll UAS Pro every <secs> s (0 = once) and forward CoT for");
    eprintln!("                  new or updated flights to the sink; option --min-risk n. Keys: https://uas.tensorust.com/#pricing");
    std::process::exit(2)
}

fn parse_args() -> io::Result<Args> {
    let mut it = std::env::args().skip(1);
    let mode = it.next().unwrap_or_else(|| usage());
    if mode == "--version" || mode == "-V" {
        println!("uas2cot {}", env!("CARGO_PKG_VERSION"));
        std::process::exit(0);
    }
    let input = it.next().unwrap_or_else(|| usage());
    let mut a = Args {
        mode,
        input,
        sink: Sink::Stdout(io::stdout()),
        uid: None,
        video: None,
        affiliation: None,
        realtime: false,
        rules: rid::AffiliationRules::default(),
        picture: false,
        pro_receiver: None,
        pro_lat: None,
        pro_lon: None,
        pro_min_risk: 0,
    };
    let mut tls_addr: Option<String> = None;
    let (mut ca, mut cert, mut key, mut any_name) = (None, None, None, false);
    while let Some(flag) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| usage());
        match flag.as_str() {
            "--udp" => a.sink = Sink::Udp(UdpSender::new(val())?),
            "--tcp" => a.sink = Sink::Tcp(TcpSender::connect(val())?),
            "--uid" => a.uid = Some(val()),
            "--video" => a.video = Some(val()),
            "--affiliation" => a.affiliation = val().chars().next(),
            "--realtime" => a.realtime = true,
            "--picture" => a.picture = true,
            "--friendly" => a.rules = a.rules.clone().friendly_id(val()),
            "--spoofed-as" => {
                a.rules = a
                    .rules
                    .clone()
                    .spoofed_as(val().chars().next().unwrap_or('s'))
            }
            "--suspicious-as" => {
                a.rules = a
                    .rules
                    .clone()
                    .suspicious_as(val().chars().next().unwrap_or('u'))
            }
            "--tls" => tls_addr = Some(val()),
            "--ca" => ca = Some(val()),
            "--cert" => cert = Some(val()),
            "--key" => key = Some(val()),
            "--tls-any-name" => any_name = true,
            "--receiver" => a.pro_receiver = Some(val()),
            "--lat" => a.pro_lat = val().parse().ok(),
            "--lon" => a.pro_lon = val().parse().ok(),
            "--min-risk" => a.pro_min_risk = val().parse().unwrap_or(0),
            _ => usage(),
        }
    }
    if let Some(addr) = tls_addr {
        a.sink = tls_sink(&addr, ca, cert, key, any_name)?;
    }
    Ok(a)
}

#[cfg(feature = "tls")]
fn tls_sink(
    addr: &str,
    ca: Option<String>,
    cert: Option<String>,
    key: Option<String>,
    any_name: bool,
) -> io::Result<Sink> {
    let (Some(ca), Some(cert), Some(key)) = (ca, cert, key) else {
        eprintln!("uas2cot: --tls needs --ca, --cert and --key (PEM files)");
        std::process::exit(2)
    };
    let (ca, cert, key) = (
        std::fs::read(ca)?,
        std::fs::read(cert)?,
        std::fs::read(key)?,
    );
    let cfg = if any_name {
        uas_cot::net::TlsConfig::from_pem_any_name(&ca, &cert, &key)?
    } else {
        uas_cot::net::TlsConfig::from_pem(&ca, &cert, &key)?
    };
    Ok(Sink::Tls(Box::new(uas_cot::net::TlsSender::connect(
        addr, &cfg,
    )?)))
}

#[cfg(not(feature = "tls"))]
fn tls_sink(
    _: &str,
    _: Option<String>,
    _: Option<String>,
    _: Option<String>,
    _: bool,
) -> io::Result<Sink> {
    eprintln!("uas2cot: built without TLS; cargo install uas-cot --features tls");
    std::process::exit(2)
}

/// Sleeps so that events go out at the pace of their timestamps.
struct Pacer {
    first: Option<(u64, std::time::Instant)>,
    on: bool,
}

impl Pacer {
    fn wait(&mut self, ts_us: u64) {
        if !self.on {
            return;
        }
        let (t0, w0) = *self.first.get_or_insert((ts_us, std::time::Instant::now()));
        let due = w0 + Duration::from_micros(ts_us.saturating_sub(t0));
        if let Some(d) = due.checked_duration_since(std::time::Instant::now()) {
            std::thread::sleep(d);
        }
    }
}

fn run_klv(a: &mut Args) -> io::Result<usize> {
    let bytes = std::fs::read(&a.input)?;
    let mut opts = fmv::Options {
        uid: a.uid.clone(),
        video_url: a.video.clone(),
        ..Default::default()
    };
    if let Some(c) = a.affiliation {
        opts.affiliation = c;
    }
    let mut pacer = Pacer {
        first: None,
        on: a.realtime,
    };
    let mut n = 0;
    for unit in misb::klv::split(&bytes) {
        let Ok(packet) = misb::st0601::Packet::from_unit(&unit) else {
            continue;
        };
        if let Some(t) = packet.timestamp() {
            pacer.wait(t);
        }
        for e in fmv::events(&packet, &opts) {
            a.sink.send(&e)?;
            n += 1;
        }
    }
    Ok(n)
}

/// Per-stream MAVLink state: vehicle types and, with `mavlink-m`, the
/// MAVLink-M gateway.
struct MavState {
    opts: mavlink::Options,
    types: [Option<u8>; 256],
    #[cfg(feature = "mavlink-m")]
    gw: uas_cot::mavlink_m::Gateway,
}

impl MavState {
    fn new(affiliation: Option<char>) -> Self {
        let mut opts = mavlink::Options::default();
        if let Some(c) = affiliation {
            opts.affiliation = c;
        }
        MavState {
            opts,
            types: [None; 256],
            #[cfg(feature = "mavlink-m")]
            gw: uas_cot::mavlink_m::Gateway::default(),
        }
    }

    /// The event for one frame, if it makes one.
    fn frame(&mut self, frame: &mavlink_tlog::FrameRef<'_>, ts: u64) -> Option<Event> {
        let sys = frame.sys_id();
        match frame.msg_id() {
            mavlink::HEARTBEAT_ID if frame.comp_id() == 1 => {
                self.types[sys as usize] = mavlink::heartbeat_mav_type(frame.payload());
                None
            }
            mavlink::GLOBAL_POSITION_INT_ID => {
                let pos = mavlink::GlobalPositionInt::parse(frame.payload())?;
                mavlink::vehicle(sys, &pos, self.types[sys as usize], ts, &self.opts)
            }
            #[cfg(feature = "mavlink-m")]
            id => self.gw.ingest(sys, id, frame.payload(), ts),
            #[cfg(not(feature = "mavlink-m"))]
            _ => None,
        }
    }
}

/// CRC_EXTRA lookup: the built-in common/ardupilot table, then MAVLink-M.
fn crc_extra(id: u32) -> Option<u8> {
    if let Some(i) = mavlink_tlog::message_info(id) {
        return Some(i.crc_extra);
    }
    #[cfg(feature = "mavlink-m")]
    {
        uas_cot::mavlink_m::crc_extra(id)
    }
    #[cfg(not(feature = "mavlink-m"))]
    {
        None
    }
}

fn run_tlog(a: &mut Args) -> io::Result<usize> {
    let file = std::fs::File::open(&a.input)?;
    let mut reader = mavlink_tlog::TlogReader::new(io::BufReader::new(file));
    let mut st = MavState::new(a.affiliation);
    let mut pacer = Pacer {
        first: None,
        on: a.realtime,
    };
    let mut n = 0;
    while let Some(rec) = reader.next_record()? {
        let (ts, frame) = (rec.timestamp_us, rec.frame);
        if frame
            .check(mavlink_tlog::CrcPolicy::Custom(crc_extra))
            .is_err()
        {
            continue;
        }
        if let Some(e) = st.frame(&frame, ts) {
            pacer.wait(ts);
            a.sink.send(&e)?;
            n += 1;
        }
    }
    Ok(n)
}

fn run_mavlink_udp(a: &mut Args) -> io::Result<usize> {
    let sock = std::net::UdpSocket::bind(&a.input)?;
    let mut st = MavState::new(a.affiliation);
    let mut buf = [0u8; 2048];
    loop {
        let len = sock.recv(&mut buf)?;
        let mut data = &buf[..len];
        while !data.is_empty() {
            let Ok(frame) = mavlink_tlog::FrameRef::parse_unchecked(data) else {
                break;
            };
            data = &data[frame.len()..];
            if frame
                .check(mavlink_tlog::CrcPolicy::Custom(crc_extra))
                .is_err()
            {
                continue;
            }
            if let Some(e) = st.frame(&frame, uas_cot::now_us()) {
                a.sink.send(&e)?;
            }
        }
    }
}

/// (linktype, timestamp us, packet) from a classic little-endian pcap.
fn read_pcap(b: &[u8]) -> io::Result<Vec<(u32, u64, &[u8])>> {
    let bad = || io::Error::new(io::ErrorKind::InvalidData, "not a little-endian pcap file");
    if b.len() < 24 {
        return Err(bad());
    }
    let nanos = match b[..4] {
        [0xd4, 0xc3, 0xb2, 0xa1] => false,
        [0x4d, 0x3c, 0xb2, 0xa1] => true,
        _ => return Err(bad()),
    };
    let lt = u32::from_le_bytes([b[20], b[21], b[22], b[23]]);
    let mut off = 24;
    let mut out = Vec::new();
    while off + 16 <= b.len() {
        let sec = u32::from_le_bytes(b[off..off + 4].try_into().expect("4 bytes")) as u64;
        let frac = u32::from_le_bytes(b[off + 4..off + 8].try_into().expect("4 bytes")) as u64;
        let cl = u32::from_le_bytes(b[off + 8..off + 12].try_into().expect("4 bytes")) as usize;
        off += 16;
        let Some(pkt) = b.get(off..off + cl) else {
            break;
        };
        out.push((
            lt,
            sec * 1_000_000 + if nanos { frac / 1000 } else { frac },
            pkt,
        ));
        off += cl;
    }
    Ok(out)
}

fn run_pcap(a: &mut Args) -> io::Result<usize> {
    let bytes = std::fs::read(&a.input)?;
    let mut opts = rid::Options::default();
    if let Some(c) = a.affiliation {
        opts.affiliation = c;
    }
    let mut tracker = remoteid::Tracker::new(remoteid::TrackerConfig {
        timeout: u64::MAX,
        ..Default::default()
    });
    let mut pacer = Pacer {
        first: None,
        on: a.realtime,
    };
    let mut n = 0;
    for (lt, ts, pkt) in read_pcap(&bytes)? {
        let frame = match lt {
            127 => match remoteid::wifi::strip_radiotap(pkt) {
                Ok(f) => f,
                Err(_) => continue,
            },
            105 => pkt,
            _ => continue,
        };
        let Ok(r) = remoteid::wifi::parse_frame(frame) else {
            continue;
        };
        let mac: String = r.source.iter().map(|b| format!("{b:02X}")).collect();
        let uas = tracker.ingest_wifi(&r, ts / 1000);
        pacer.wait(ts);
        let events = if a.picture {
            // A Wi-Fi capture carries no video, so there is no camera ground
            // target here; the headline, model identity and joined takeoff
            // point still apply.
            rid::tracked_picture(uas, Some(&mac), ts, &opts, &a.rules, None)
        } else {
            rid::tracked_with(uas, Some(&mac), ts, &opts, &a.rules)
        };
        for e in events {
            a.sink.send(&e)?;
            n += 1;
        }
    }
    Ok(n)
}

/// UAS Pro: multi-receiver fusion, spoofing / cloning detection and FAA
/// airspace checks on the server, forwarded to TAK as risk-typed CoT.
#[cfg(feature = "pro")]
mod pro {
    use super::Args;
    use std::io;

    const BASE: &str = "https://uas.tensorust.com";

    fn key() -> io::Result<String> {
        std::env::var("TUAS_KEY").map_err(|_| {
            io::Error::new(
                io::ErrorKind::Other,
                "set TUAS_KEY to a UAS Pro API key (https://uas.tensorust.com/#pricing)",
            )
        })
    }

    fn base() -> String {
        std::env::var("TUAS_BASE").unwrap_or_else(|_| BASE.to_string())
    }

    fn body(r: Result<ureq::Response, ureq::Error>) -> io::Result<serde_json::Value> {
        let r = match r {
            Ok(r) => r,
            Err(ureq::Error::Status(s, r)) => {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("UAS Pro HTTP {s}: {}", r.into_string().unwrap_or_default()),
                ))
            }
            Err(e) => return Err(io::Error::new(io::ErrorKind::Other, e.to_string())),
        };
        let s = r.into_string()?;
        serde_json::from_str(&s).map_err(|e| io::Error::new(io::ErrorKind::Other, e))
    }

    pub(super) fn run_capture(a: &mut Args) -> io::Result<usize> {
        let bytes = std::fs::read(&a.input)?;
        let mut url = format!(
            "{}/api/v1/rid/analyze?include=cot&receiver={}",
            base(),
            a.pro_receiver.as_deref().unwrap_or("rx1")
        );
        if let (Some(lat), Some(lon)) = (a.pro_lat, a.pro_lon) {
            url.push_str(&format!("&lat={lat}&lon={lon}"));
        }
        let j = body(
            ureq::post(&url)
                .set("Authorization", &format!("Bearer {}", key()?))
                .set("Content-Type", "application/octet-stream")
                .send_bytes(&bytes),
        )?;
        eprintln!("uas2cot: UAS Pro {}", j["summary"]);
        let mut n = 0;
        for x in j["cot"].as_array().into_iter().flatten() {
            if let Some(xml) = x.as_str() {
                a.sink.send_xml(xml)?;
                n += 1;
            }
        }
        Ok(n)
    }

    pub(super) fn run_feed(a: &mut Args) -> io::Result<usize> {
        let every: u64 = a.input.parse().map_err(|_| {
            io::Error::new(io::ErrorKind::Other, "pro-feed <seconds>: 0 polls once")
        })?;
        let key = key()?;
        let mut since = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0)
            .saturating_sub(10 * 60_000);
        let mut n = 0;
        loop {
            let url = format!(
                "{}/api/v1/feed/cot?since={since}&min_risk={}&stale_s={}",
                base(),
                a.pro_min_risk,
                (every * 3).max(60)
            );
            let j = body(
                ureq::get(&url)
                    .set("Authorization", &format!("Bearer {key}"))
                    .call(),
            )?;
            for x in j["events"].as_array().into_iter().flatten() {
                if let Some(xml) = x.as_str() {
                    a.sink.send_xml(xml)?;
                    n += 1;
                }
            }
            if let Some(now) = j["now"].as_u64() {
                since = now;
            }
            if every == 0 {
                return Ok(n);
            }
            std::thread::sleep(std::time::Duration::from_secs(every));
        }
    }
}

#[cfg(not(feature = "pro"))]
mod pro {
    use super::Args;
    use std::io;
    pub(super) fn run_capture(_: &mut Args) -> io::Result<usize> {
        Err(io::Error::new(
            io::ErrorKind::Other,
            "built without UAS Pro; cargo install uas-cot --features pro",
        ))
    }
    pub(super) fn run_feed(a: &mut Args) -> io::Result<usize> {
        run_capture(a)
    }
}

fn main() {
    let r = parse_args().and_then(|mut a| match a.mode.as_str() {
        "klv" => run_klv(&mut a),
        "tlog" => run_tlog(&mut a),
        "pcap" => run_pcap(&mut a),
        "mavlink-udp" => run_mavlink_udp(&mut a),
        "pro" => pro::run_capture(&mut a),
        "pro-feed" => pro::run_feed(&mut a),
        _ => usage(),
    });
    match r {
        Ok(n) => eprintln!("uas2cot: {n} events"),
        Err(e) => {
            eprintln!("uas2cot: {e}");
            std::process::exit(1);
        }
    }
}
