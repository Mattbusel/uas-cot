{
  description = "uas2cot: Remote ID, MAVLink and MISB KLV drone telemetry to Cursor on Target for ATAK, WinTAK and TAK Server";

  inputs.nixpkgs.url = "https://flakehub.com/f/NixOS/nixpkgs/0.1";

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAllSystems = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
      cargo = (builtins.fromTOML (builtins.readFile ./Cargo.toml)).package;
    in
    {
      packages = forAllSystems (pkgs: rec {
        uas2cot = pkgs.rustPlatform.buildRustPackage {
          pname = "uas2cot";
          version = cargo.version;
          src = ./.;
          cargoLock.lockFile = ./Cargo.lock;
          buildFeatures = [ "pro" "tls" "mavlink-m" ];
          cargoBuildFlags = [ "--bin" "uas2cot" "--bin" "mavlinkm-check" ];
          # CI runs the test suite (cargo test); this build only compiles the CLI.
          doCheck = false;
          meta = {
            description = cargo.description;
            homepage = "https://github.com/Mattbusel/uas-cot";
            license = with pkgs.lib.licenses; [ mit asl20 ];
            mainProgram = "uas2cot";
          };
        };
        default = uas2cot;
      });
    };
}
