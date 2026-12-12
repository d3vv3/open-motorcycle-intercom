use std::{env, fs, path::Path, process::Command};

fn git(manifest: &Path, args: &[&str]) -> Option<String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(manifest)
        .args(args)
        .output()
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8(output.stdout).ok())
        .flatten()
        .map(|text| text.trim().to_owned())
}

fn main() {
    let manifest = env::var("CARGO_MANIFEST_DIR").unwrap();
    let manifest = Path::new(&manifest);
    let out = env::var("OUT_DIR").unwrap();
    let out = Path::new(&out);
    println!("cargo:rerun-if-changed=build.rs");
    // The release packager builds from a git archive (no HEAD) and names the version/SHA itself.
    for name in ["OMI_FIRMWARE_VERSION", "OMI_GIT_SHA"] {
        println!("cargo:rerun-if-env-changed={name}");
    }
    let version =
        env::var("OMI_FIRMWARE_VERSION").unwrap_or_else(|_| env::var("CARGO_PKG_VERSION").unwrap());
    let sha = env::var("OMI_GIT_SHA")
        .ok()
        .or_else(|| git(manifest, &["rev-parse", "--verify", "HEAD"]))
        .unwrap_or_else(|| "unavailable-no-git-head".to_owned());
    for name in ["HEAD", "packed-refs"] {
        if let Some(path) = git(
            manifest,
            &["rev-parse", "--path-format=absolute", "--git-path", name],
        ) {
            println!("cargo:rerun-if-changed={path}");
        }
    }
    if let Some(reference) = git(manifest, &["symbolic-ref", "-q", "HEAD"])
        && let Some(path) = git(
            manifest,
            &[
                "rev-parse",
                "--path-format=absolute",
                "--git-path",
                &reference,
            ],
        )
    {
        println!("cargo:rerun-if-changed={path}");
    }
    let metadata = format!("version={version}\nsource_sha={sha}\nbridge=6\nmesh=5\n");
    let identity = format!("{}\n", metadata.trim_end().replace('\n', " "));
    assert!(identity.is_ascii() && identity.len() <= 512);
    fs::write(out.join("integration-metadata.txt"), metadata).unwrap();
    fs::write(out.join("usb-identity.txt"), identity).unwrap();
    if env::var("CARGO_CFG_TARGET_ARCH").unwrap() != "arm" {
        return;
    }
    for file in ["memory.x", "integration.x"] {
        fs::copy(manifest.join(file), out.join(file)).unwrap();
        println!("cargo:rerun-if-changed={file}");
    }
    println!("cargo:rustc-link-search={}", out.display());
    let flags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    if !flags
        .split('\u{1f}')
        .any(|flag| flag == "link-arg=-Tlink.x")
    {
        println!("cargo:rustc-link-arg-bin=nrf-embassy-firmware=-Tlink.x");
    }
    println!("cargo:rustc-link-arg-bin=nrf-embassy-firmware=-Tintegration.x");
    println!("cargo:rustc-link-arg-bin=nrf-embassy-firmware=--nmagic");
}
