# ESP32-S3 (Xtensa) needs Espressif's Rust fork, installed by `espup` as
# prebuilt Linux binaries. NixOS can't run those directly, so this builds an
# FHS environment (a standard /lib, /usr layout) where they work.
#
#   nix-shell                             # interactive shell (shell.nix)
#   $(nix-build fhs.nix --no-out-link)/bin/esp-rust -c '<command>'   # one command
#
# Inside, once:   espup install --targets esp32s3 --std false
# Then:           . ~/export-esp.sh && cargo build --release
{ pkgs ? import <nixpkgs> {} }:
pkgs.buildFHSEnv {
  name = "esp-rust";
  targetPkgs = p: with p; [
    rustup espup espflash
    gcc binutils pkg-config
    openssl zlib libxml2 stdenv.cc.cc.lib
    python3 git curl
  ];
  runScript = "bash";
}
