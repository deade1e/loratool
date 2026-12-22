{ pkgs ? import <nixpkgs> {} }:
pkgs.mkShell {
  packages = with pkgs; [ rustup probe-rs-tools (python3.withPackages (p: [ p.pyserial ])) ];
  # nrf-sdc / nrf-mpsl generate bindings to Nordic's C headers at build time:
  # that needs libclang and a bare-metal ARM C library's headers.
  LIBCLANG_PATH = "${pkgs.libclang.lib}/lib";
  BINDGEN_EXTRA_CLANG_ARGS = "-isystem ${pkgs.libclang.lib}/lib/clang/${pkgs.lib.versions.major pkgs.libclang.version}/include -isystem ${pkgs.gcc-arm-embedded}/arm-none-eabi/include";
}
