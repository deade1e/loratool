# Interactive ESP32-S3 Rust shell (see fhs.nix).
{ pkgs ? import <nixpkgs> {} }:
(import ./fhs.nix { inherit pkgs; }).env
