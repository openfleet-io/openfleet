use std::io::Result;

fn main() -> Result<()> {
    let protoc_path = protoc_bin_vendored::protoc_bin_path()
        .expect("failed to locate vendored protoc binary");
    std::env::set_var("PROTOC", protoc_path);

    let mut config = prost_build::Config::new();
    config.type_attribute(".", "#[derive(serde::Serialize, serde::Deserialize)]");
    config.compile_protos(
        &[
            "proto/fleet/v1/entity.proto",
            "proto/fleet/v1/command.proto",
        ],
        &["proto"],
    )?;

    println!("cargo:rerun-if-changed=proto/fleet/v1/entity.proto");
    println!("cargo:rerun-if-changed=proto/fleet/v1/command.proto");
    Ok(())
}
