//! `vision-viewer [<recording.rrd> | --connect <url>]`.

fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let target = match vision_viewer::parse_args(&args) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("vision-viewer: {e}");
            return std::process::ExitCode::from(2);
        }
    };
    match vision_viewer::run(target) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("vision-viewer: {e:#}");
            std::process::ExitCode::FAILURE
        }
    }
}
