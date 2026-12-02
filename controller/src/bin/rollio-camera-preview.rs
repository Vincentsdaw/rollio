fn main() {
    if let Err(error) = rollio::run_camera_preview() {
        eprintln!("rollio-camera-preview: {error}");
        std::process::exit(1);
    }
}
