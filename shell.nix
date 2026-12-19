{ pkgs ? import <nixpkgs> {} }:
pkgs.mkShell {
  packages = with pkgs; [ rustup probe-rs-tools (python3.withPackages (p: [ p.pyserial ])) ];
}
