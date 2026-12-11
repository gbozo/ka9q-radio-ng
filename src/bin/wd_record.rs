//! `wd-record` compatibility entry point.
//!
//! The full C wd-record is a separate recorder with WSPRDaemon-specific
//! metadata, notch filtering and database integration.  This entry point
//! translates its command line onto the existing `pcmrecord` implementation
//! so the standard WSPRDaemon invocation (`-W`, 1-minute aligned files) and
//! the common recording options work today.  The deeper wd-record-only
//! features are reported as unsupported rather than silently ignored.

use std::process::{exit, Command};
use std::time::Duration;

fn usage() {
    eprintln!(
        "wd-record {} (pcmrecord compatibility shim)\n\
         usage: wd-record [-c] [-d DIR] [-e CMD] [-f] [-j] [-m SEC]\n\
                          [-o SOURCE] [-r] [-s] [-t SEC] [-v] [-L SEC]\n\
                          [-S SSRC] [-x SEC] [-W] [config.conf]\n\
           -W, --wd-mode   WSPRDaemon 1-minute aligned recordings\n\
         Unsupported wd-record-only options (-E/-q/-Y, sync-*, -P) are rejected.\n",
        ka9q_radio::VERSION
    );
}

fn pcmrecord_command() -> String {
    if let Ok(exe) = std::env::current_exe() {
        let candidate = exe.with_file_name("pcmrecord");
        if candidate.exists() {
            return candidate.to_string_lossy().into_owned();
        }
    }
    "pcmrecord".into()
}

#[derive(Debug, Default)]
struct Args {
    pcm: Vec<String>,
    wd_mode: bool,
    length: Option<f64>,
}

fn parse(args: Vec<String>) -> Result<Args, String> {
    let mut out = Args::default();
    let mut it = args.into_iter().peekable();
    while let Some(a) = it.next() {
        let need = |it: &mut std::iter::Peekable<std::vec::IntoIter<String>>| {
            it.next().ok_or_else(|| format!("{a}: missing argument"))
        };
        match a.as_str() {
            "-h" | "--help" => {
                usage();
                exit(0);
            }
            "-V" | "--version" => {
                println!("wd-record {}", ka9q_radio::VERSION);
                exit(0);
            }
            "-c" | "--catmode" | "--stdout" => out.pcm.push("--stdout".into()),
            "-d" | "--directory" => {
                out.pcm.push("-d".into());
                out.pcm.push(need(&mut it)?);
            }
            "-e" | "--exec" => {
                out.pcm.push("-e".into());
                out.pcm.push(need(&mut it)?);
            }
            "-f" | "--flush" => out.pcm.push("--flush".into()),
            "-j" | "--jt" => out.pcm.push("--jt".into()),
            "-l" | "--locale" => {
                let _ = need(&mut it)?;
            }
            "-m" | "--minfiletime" | "--mintime" => {
                out.pcm.push("-m".into());
                out.pcm.push(need(&mut it)?);
            }
            "-o" | "--source" => {
                out.pcm.push("-o".into());
                out.pcm.push(need(&mut it)?);
            }
            "-r" | "--raw" => out.pcm.push("--raw".into()),
            "-s" | "--subdirectories" | "--subdirs" => out.pcm.push("-s".into()),
            "-t" | "--timeout" => {
                out.pcm.push("-t".into());
                out.pcm.push(need(&mut it)?);
            }
            "-v" | "--verbose" => out.pcm.push("-v".into()),
            "-L" | "--lengthlimit" | "--limit" => {
                let v = need(&mut it)?;
                out.pcm.push("-L".into());
                out.pcm.push(v.clone());
                out.length = v.parse().ok();
            }
            "-S" | "--ssrc" => {
                out.pcm.push("-S".into());
                out.pcm.push(need(&mut it)?);
            }
            "-x" | "--max_length" => {
                out.pcm.push("-x".into());
                out.pcm.push(need(&mut it)?);
            }
            "-W" | "--wd_mode" => out.wd_mode = true,
            "-E" | "--error" | "-q" | "--wd_errors" | "-Y" | "--wd_tolerance" => {
                let _ = need(&mut it)?;
                eprintln!("wd-record: WSPRDaemon-only option {a} is not implemented");
            }
            "--sync-ssrc" | "--sync-frequency" | "--sync-pretrigger" | "--leaky-folding-filter" => {
                let _ = need(&mut it)?;
                eprintln!("wd-record: WSPRDaemon-only option {a} is not implemented");
            }
            "--sync-record" | "--no-output" | "--filter-500" | "--leaky-folding" => {
                eprintln!("wd-record: WSPRDaemon-only option {a} is not implemented");
            }
            other if other.starts_with('-') => {
                return Err(format!("unknown option {other}"));
            }
            other => out.pcm.push(other.into()),
        }
    }
    if out.wd_mode {
        if out.length.is_none() {
            out.pcm.extend(["--length".into(), "60".into()]);
        }
        out.pcm
            .extend(["--jt".into(), "--pad".into(), "--reset".into()]);
    }
    Ok(out)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let parsed = parse(args).unwrap_or_else(|e| {
        eprintln!("wd-record: {e}");
        usage();
        exit(2);
    });
    let program = pcmrecord_command();
    let mut child = Command::new(&program)
        .args(&parsed.pcm)
        .spawn()
        .unwrap_or_else(|e| {
            eprintln!("wd-record: cannot run {program}: {e}");
            exit(1);
        });
    // Forward termination naturally: pcmrecord installs its own handlers and
    // finalizes recordings, so wait rather than killing it.
    loop {
        match child.try_wait() {
            Ok(Some(status)) => exit(status.code().unwrap_or(1)),
            Ok(None) => std::thread::sleep(Duration::from_millis(200)),
            Err(e) => {
                eprintln!("wd-record: {e}");
                exit(1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(args: &[&str]) -> Vec<String> {
        parse(args.iter().map(|s| s.to_string()).collect())
            .unwrap()
            .pcm
    }

    #[test]
    fn wd_mode_is_one_minute_aligned() {
        let a = parse(vec!["-W".to_string()]).unwrap();
        assert!(a.wd_mode);
        assert!(a.pcm.windows(2).any(|w| w == ["--length", "60"]));
        assert!(a.pcm.iter().any(|s| s == "--jt"));
        assert!(a.pcm.iter().any(|s| s == "--pad"));
        assert!(a.pcm.iter().any(|s| s == "--reset"));
    }

    #[test]
    fn common_options_forward() {
        assert_eq!(
            p(&["-d", "/tmp", "-S", "0x1234", "-r", "-t", "5", "-v"]),
            vec!["-d", "/tmp", "-S", "0x1234", "--raw", "-t", "5", "-v"]
        );
    }
}
