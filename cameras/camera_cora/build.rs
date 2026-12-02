use std::env;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let cpp_dir = manifest_dir.join("cpp");
    let src_dir = manifest_dir.join("src");
    let header = cpp_dir.join("include").join("cora_camera_decode.h");
    println!("cargo:rerun-if-changed={}", cpp_dir.display());
    println!(
        "cargo:rerun-if-changed={}",
        src_dir.join("cora_types.cpp").display()
    );
    println!(
        "cargo:rerun-if-changed={}",
        src_dir.join("cora_types.hpp").display()
    );

    let bindings = bindgen::Builder::default()
        .header(header.display().to_string())
        .allowlist_function("cora_decode_.*")
        .allowlist_type("cora_.*_t")
        .allowlist_var("CORA_DECODE_.*")
        .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
        .generate()
        .expect("bindgen failed for cora_camera_decode.h");
    let out = PathBuf::from(env::var("OUT_DIR").unwrap()).join("cora_camera_sys.rs");
    bindings.write_to_file(&out).expect("write bindgen output");

    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .include(cpp_dir.join("include"))
        .include(&src_dir)
        .file(cpp_dir.join("cora_camera_decode.cpp"))
        .file(src_dir.join("cora_types.cpp"))
        .compile("cora_camera_decode");
    println!("cargo:rustc-link-lib=dylib=stdc++");
}
