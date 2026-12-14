//! `vision-console [--rerun <url>]`.

fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let url = match vision_console::parse_args(&args) {
        Ok(u) => u,
        Err(e) => {
            eprintln!("vision-console: {e}");
            return std::process::ExitCode::from(2);
        }
    };
    match vision_console::run(&url) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("vision-console: {e:#}");
            std::process::ExitCode::FAILURE
        }
    }
}
