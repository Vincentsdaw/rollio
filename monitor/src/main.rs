fn main() {
    if std::env::args()
        .skip(1)
        .any(|arg| arg == "--version" || arg == "-V")
    {
        println!(
            "{} {}",
            env!("CARGO_PKG_NAME"),
            rollio_build_info::LONG_VERSION
        );
        return;
    }
    println!("{} stub", env!("CARGO_PKG_NAME"));
}
