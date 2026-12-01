use std::env;

const FFMPEG_VERSION_CFGS: [(&str, &str); 2] = [
    ("DEP_FFMPEG_FFMPEG_5_0", "rollio_ffmpeg_5_0"),
    ("DEP_FFMPEG_FFMPEG_5_1", "rollio_ffmpeg_5_1"),
];

fn main() {
    for (env_name, cfg_name) in FFMPEG_VERSION_CFGS {
        println!("cargo:rustc-check-cfg=cfg({cfg_name})");
        println!("cargo:rerun-if-env-changed={env_name}");
        if env::var(env_name).as_deref() == Ok("true") {
            println!("cargo:rustc-cfg={cfg_name}");
        }
    }
}
