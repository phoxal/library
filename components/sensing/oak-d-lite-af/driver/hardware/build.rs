use std::{
    env, fs,
    io::Write as _,
    path::{Path, PathBuf},
    process::Command,
};

const DEPTHAI_RELEASE_EPOCH: &str = "1769505852";
const CACHED_ARCHIVES: &[(&str, &str)] = &[
    ("bzip2.tar.gz", "BZip2/1.0.8-p0/9125bd6/v1.0.8-p0.tar.gz"),
    (
        "fp16.tar.gz",
        "FP16/luxonis-0.0.0/40e9723/c911175d2717e562976e606c6e5f799bf40cf94e.tar.gz",
    ),
    ("zlib.tar.gz", "ZLIB/1.2.11-p2/fb8b648/v1.2.11-p2.tar.gz"),
    (
        "filesystem.tar.gz",
        "ghc_filesystem/1.5.14-luxonis/1cee5c9/d29630953f3526b61842d937764f012503a79ec3.tar.gz",
    ),
    (
        "libarchive.tar.gz",
        "libarchive-luxonis/hunter-3.5.2/ca5cd0f/45baa3a3e57104519e1165bcd5ac29c3bd8c9f3a.tar.gz",
    ),
    (
        "libnop.tar.gz",
        "libnop/1.0-ec8f75a/32f40f0/ab842f51dc2eb13916dc98417c2186b78320ed10.tar.gz",
    ),
    ("lzma.tar.gz", "lzma/5.2.3-p4/09d7d8c/v5.2.3-p4.tar.gz"),
    ("json.tar.gz", "nlohmann_json/3.9.1/f8a20a7/v3.9.1.tar.gz"),
    ("spdlog.tar.gz", "spdlog/1.8.2/4437f35/v1.8.2.tar.gz"),
];
const FIRMWARE: &[&str] = &[
    "depthai-device-fwp-0f6d2cc12723f414dce437d438d124f340f5789b.tar.xz",
    "depthai-bootloader-fwp-0.0.28.tar.xz",
];

fn run(command: &mut Command) {
    let status = command
        .status()
        .unwrap_or_else(|error| panic!("Could not run {command:?}: {error}"));
    assert!(status.success(), "{command:?} failed with {status}");
}

fn unpack(archive: &Path, destination: &Path) {
    assert!(
        archive.is_file(),
        "Native input {} is missing. Build the camera Driver through Studio to capture its pinned inputs.",
        archive.display()
    );
    fs::create_dir_all(destination).expect("create the extracted source directory");
    run(Command::new("tar")
        .args(["-xzf"])
        .arg(archive)
        .args(["--strip-components=1", "-C"])
        .arg(destination));
}

fn main() {
    println!("cargo::rerun-if-changed=native");
    println!("cargo::rerun-if-changed=native-inputs");
    // macOS checks the Rust hardware API. The managed ARM64 Linux builder
    // links the native Driver with its provisioned compiler and packages.
    if env::var("HOST") != env::var("TARGET")
        || env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("linux")
    {
        return;
    }
    let package =
        PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("Cargo package directory"));
    let inputs = package.join("native-inputs");
    let native = package.join("native");
    let output = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo build output directory"));
    let workspace = output.join("oak");
    match fs::remove_dir_all(&workspace) {
        Ok(()) => (),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => (),
        Err(error) => panic!("Cannot reset the camera build workspace: {error}"),
    }
    let depthai = workspace.join("depthai");
    let xlink = workspace.join("xlink");
    let hunter = workspace.join("hunter");
    let psimd = workspace.join("psimd");
    for (name, destination) in [
        ("depthai.tar.gz", depthai.clone()),
        (
            "depthai-shared.tar.gz",
            depthai.join("shared/depthai-shared"),
        ),
        (
            "bootloader-shared.tar.gz",
            depthai.join("shared/depthai-bootloader-shared"),
        ),
        ("xlink.tar.gz", xlink.clone()),
        ("hunter.tar.gz", hunter.clone()),
        ("psimd.tar.gz", psimd.clone()),
    ] {
        unpack(&inputs.join(name), &destination);
    }
    for (source, patch) in [
        (&depthai, "depthai-descriptors.patch"),
        (&xlink, "xlink-descriptors.patch"),
    ] {
        run(Command::new("patch")
            .current_dir(source)
            .args(["--batch", "--forward", "--fuzz=0", "-p1", "-i"])
            .arg(native.join(patch)));
    }
    let config = depthai.join("cmake/Hunter/config.cmake");
    let text = fs::read_to_string(&config).expect("read the pinned Hunter configuration");
    let anchor = "        FP16_BUILD_BENCHMARKS=OFF";
    assert_eq!(
        text.matches(anchor).count(),
        1,
        "unexpected FP16 source configuration"
    );
    fs::write(
        &config,
        text.replace(
            anchor,
            &format!("        PSIMD_SOURCE_DIR=$ENV{{PHOXAL_OAK_PSIMD}}\n{anchor}"),
        ),
    )
    .expect("configure the captured PSIMD source");
    writeln!(
        fs::OpenOptions::new()
            .append(true)
            .open(depthai.join("CMakeLists.txt"))
            .expect("open the DepthAI project"),
        "\ninclude(\"${{PHOXAL_OAK_CMAKE}}\")"
    )
    .expect("include the camera Driver build targets");

    let downloads = hunter.join("_Base/Download");
    for (name, relative) in CACHED_ARCHIVES {
        let destination = downloads.join(relative);
        fs::create_dir_all(destination.parent().expect("dependency archive parent"))
            .expect("create the native dependency cache");
        fs::copy(inputs.join(name), destination).expect("stage a verified dependency archive");
    }
    let build = workspace.join("build");
    let resources = build.join("resources");
    fs::create_dir_all(&resources).expect("create the camera firmware resource directory");
    for name in FIRMWARE {
        fs::copy(inputs.join(name), resources.join(name)).expect("stage verified camera firmware");
    }

    let cmake = || {
        let mut command = Command::new("cmake");
        command
            .env("SOURCE_DATE_EPOCH", DEPTHAI_RELEASE_EPOCH)
            .env("HUNTER_ROOT", &hunter)
            .env("PHOXAL_OAK_PSIMD", &psimd);
        command
    };
    run(cmake()
        .arg("-S")
        .arg(&depthai)
        .arg("-B")
        .arg(&build)
        .args([
            "-G",
            "Ninja",
            "-DCMAKE_BUILD_TYPE=Release",
            "-DDEPTHAI_INSTALL=OFF",
            "-DDEPTHAI_ENABLE_CURL=OFF",
            "-DDEPTHAI_ENABLE_BACKWARD=OFF",
            "-DDEPTHAI_OPENCV_SUPPORT=OFF",
            "-DXLINK_LIBUSB_SYSTEM=ON",
            "-DHUNTER_USE_CACHE_SERVERS=NO",
            "-DHUNTER_STATUS_PRINT=OFF",
            "-DHUNTER_JOBS_NUMBER=1",
        ])
        .arg(format!(
            "-DCMAKE_TOOLCHAIN_FILE={}",
            native.join("toolchain.cmake").display()
        ))
        .arg(format!("-DDEPTHAI_XLINK_LOCAL={}", xlink.display()))
        .arg(format!(
            "-DPHOXAL_OAK_SHIM={}",
            native.join("stream.cpp").display()
        ))
        .arg(format!(
            "-DPHOXAL_OAK_CMAKE={}",
            native.join("driver.cmake").display()
        )));
    run(cmake().arg("--build").arg(&build).args([
        "--target",
        "phoxal_oak_stream",
        "--parallel",
        "1",
    ]));
    for archive in fs::read_to_string(build.join("phoxal-archives"))
        .expect("read the native link inputs")
        .lines()
    {
        let path = Path::new(archive);
        let library = path
            .file_stem()
            .and_then(|name| name.to_str())
            .and_then(|name| name.strip_prefix("lib"))
            .expect("native build produced a static library");
        println!(
            "cargo::rustc-link-search=native={}",
            path.parent().expect("native library directory").display()
        );
        println!("cargo::rustc-link-lib=static={library}");
    }
    println!("cargo::rustc-link-lib=usb-1.0");
    println!("cargo::rustc-link-lib=stdc++");
}
