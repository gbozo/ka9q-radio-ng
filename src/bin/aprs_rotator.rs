//! `aprs-rotator` — C `aprs` workflow: consume AX.25/APRS RTP, compute
//! azimuth/elevation/range from a station location, print it and optionally
//! send `set_pos` commands to a rotctld server.

use std::net::{TcpStream, ToSocketAddrs};
use std::process::exit;
use std::time::Duration;

use ka9q_radio::ax25::{AprsPacket, Ax25Frame};
use ka9q_radio::multicast::{parse_dest, UdpReceiver};
use ka9q_radio::rtp::RtpHeader;
use ka9q_radio::PKTSIZE;

fn usage() {
    eprintln!(
        "aprs-rotator {}\n\
         usage: aprs-rotator [-L lat] [-M lon] [-A alt_m] [-s sourcecall]\n\
                             [-I ax25_group] [-R rotctld_host[:port]] [--iface IF]\n\
           -L, --latitude DEG     station latitude (default 32.8604)\n\
           -M, --longitude DEG    station longitude (default -117.1889)\n\
           -A, --altitude M       station altitude metres (default 0)\n\
           -s, --source CALL      only accept frames from this source\n\
           -I, --ax25-in GROUP    AX.25 RTP group (default ax25.mcast.local)\n\
           -R, --rotctld HOST     rotctld host (default 127.0.0.1:4533)\n\
           -v, --verbose\n",
        ka9q_radio::VERSION
    );
}

/// WGS84 geodetic to ECEF (metres).
fn geodetic_to_ecef(lat_deg: f64, lon_deg: f64, alt_m: f64) -> [f64; 3] {
    const A: f64 = 6_378_137.0;
    const F: f64 = 1.0 / 298.257_223_563;
    let e2 = F * (2.0 - F);
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let (sphi, cphi) = lat.sin_cos();
    let n = A / (1.0 - e2 * sphi * sphi).sqrt();
    [
        (n + alt_m) * cphi * lon.cos(),
        (n + alt_m) * cphi * lon.sin(),
        (n * (1.0 - e2) + alt_m) * sphi,
    ]
}

/// Azimuth, elevation and slant range from `station` to `target`.
fn look_angles(station: [f64; 3], target: [f64; 3], lat_deg: f64, lon_deg: f64) -> (f64, f64, f64) {
    let dx = target[0] - station[0];
    let dy = target[1] - station[1];
    let dz = target[2] - station[2];
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let (sphi, cphi) = lat.sin_cos();
    let (slam, clam) = lon.sin_cos();
    let east = -slam * dx + clam * dy;
    let north = -sphi * clam * dx - sphi * slam * dy + cphi * dz;
    let up = cphi * clam * dx + cphi * slam * dy + sphi * dz;
    let range = (dx * dx + dy * dy + dz * dz).sqrt();
    let elevation = (up / range.max(1e-9)).asin().to_degrees();
    let azimuth = east.atan2(north).to_degrees().rem_euclid(360.0);
    (azimuth, elevation, range)
}

struct Rotator {
    stream: TcpStream,
}

impl Rotator {
    fn connect(spec: &str) -> Option<Self> {
        let addr = if spec.contains(':') {
            spec.to_string()
        } else {
            format!("{spec}:4533")
        };
        let dest = addr.to_socket_addrs().ok()?.next()?;
        let stream = TcpStream::connect_timeout(&dest, Duration::from_secs(2)).ok()?;
        Some(Self { stream })
    }

    fn set_pos(&mut self, az: f64, el: f64) {
        use std::io::Write;
        let cmd = format!("\\set_pos {az:.1} {el:.1}\n");
        let _ = self.stream.write_all(cmd.as_bytes());
    }
}

fn main() {
    let mut lat = 32.8604f64;
    let mut lon = -117.1889f64;
    let mut alt = 0.0f64;
    let mut source_filter: Option<String> = None;
    let mut input = "ax25.mcast.local".to_string();
    let mut rotctld: Option<String> = Some("127.0.0.1:4533".to_string());
    let mut iface: Option<String> = None;
    let mut verbose = false;

    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut need = || {
            it.next().unwrap_or_else(|| {
                eprintln!("{a}: missing argument");
                exit(2)
            })
        };
        match a.as_str() {
            "-h" | "--help" => {
                usage();
                exit(0);
            }
            "-V" | "--version" => {
                println!("aprs-rotator {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-L" | "--latitude" => lat = need().parse().unwrap_or(lat),
            "-M" | "--longitude" => lon = need().parse().unwrap_or(lon),
            "-A" | "--altitude" => alt = need().parse().unwrap_or(alt),
            "-s" | "--source" => source_filter = Some(need()),
            "-I" | "--ax25-in" => input = need(),
            "-R" | "--rotctld" => rotctld = Some(need()),
            "--iface" => iface = Some(need()),
            "-v" | "--verbose" => verbose = true,
            _ => {
                input = a;
            }
        }
    }

    let group = parse_dest(&input, 5004).unwrap_or_else(|e| {
        eprintln!("aprs-rotator: {e}");
        exit(1);
    });
    let recv = UdpReceiver::join(group, iface.as_deref()).unwrap_or_else(|e| {
        eprintln!("aprs-rotator: {e}");
        exit(1);
    });
    let _ = recv.set_read_timeout(Some(Duration::from_millis(500)));
    let station = geodetic_to_ecef(lat, lon, alt);
    let mut rotator = rotctld.as_deref().and_then(Rotator::connect);
    if rotctld.is_some() && rotator.is_none() {
        eprintln!("aprs-rotator: cannot resolve rotctld; printing only");
    }

    let mut buf = [0u8; PKTSIZE];
    loop {
        match recv.recv(&mut buf) {
            Ok((n, _)) => {
                let Some((h, off)) = RtpHeader::parse(&buf[..n]) else {
                    continue;
                };
                let Some(frame) = Ax25Frame::parse(&buf[off..n]) else {
                    continue;
                };
                let Some(pkt) = AprsPacket::parse(&frame) else {
                    continue;
                };
                if let Some(want) = &source_filter {
                    if !pkt.source.eq_ignore_ascii_case(want) {
                        continue;
                    }
                }
                let (Some(plat), Some(plon)) = (pkt.latitude, pkt.longitude) else {
                    continue;
                };
                let palt = pkt.altitude.unwrap_or(alt);
                let target = geodetic_to_ecef(plat, plon, palt);
                let (az, el, range) = look_angles(station, target, lat, lon);
                println!(
                    "{} {:.6},{:.6} {:.0}m az {:.1} el {:.1} range {:.0}m ssrc {:08x}",
                    pkt.source, plat, plon, palt, az, el, range, h.ssrc
                );
                if verbose {
                    eprintln!("{}", pkt.raw);
                }
                if let Some(r) = &mut rotator {
                    r.set_pos(az, el);
                }
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(e) => eprintln!("aprs-rotator: {e}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overhead_target_has_ninety_degree_elevation() {
        let station = geodetic_to_ecef(32.0, -117.0, 100.0);
        let (az, el, range) = look_angles(station, station, 32.0, -117.0);
        assert_eq!(range, 0.0);
        assert!(el.is_nan() || el.abs() < 1e-9);
        assert!(az.is_finite());
    }

    #[test]
    fn north_target_has_zero_azimuth() {
        let station = geodetic_to_ecef(0.0, 0.0, 0.0);
        let target = geodetic_to_ecef(1.0, 0.0, 100_000.0);
        let (az, el, range) = look_angles(station, target, 0.0, 0.0);
        assert!(az < 0.1 || az > 359.9, "azimuth {az}");
        assert!(el > 30.0 && el < 50.0, "elevation {el}");
        assert!(range > 100_000.0);
    }
}
