use std::env;

fn main() {
    println!("cargo::rerun-if-changed=build.rs");

    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("linux") {
        return;
    }

    // A distributed simulator can carry MuJoCo in lib/ beside the executable.
    // $ORIGIN is expanded by the dynamic loader, not by the build-time shell.
    println!("cargo::rustc-link-arg=-Wl,-rpath,$ORIGIN/lib");

    // See: https://github.com/davidhozic/mujoco-rs/issues/308
    let lib_dir = env::var("DEP_MUJOCO_LIB_DIR") //
        .expect("mujoco-rs did not expose its library directory");

    println!("cargo::rustc-link-arg=-Wl,-rpath,{lib_dir}");
}
