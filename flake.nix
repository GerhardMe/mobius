{
  description = "Mobius - fast particle physics on curved 2D surfaces, on the CPU or the GPU";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs =
    {
      self,
      nixpkgs,
      flake-utils,
    }:
    flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = nixpkgs.legacyPackages.${system};

        # geometry-central (meshes as surfaces, geodesics), not in nixpkgs:
        # built from GitHub, Eigen from nixpkgs (its build would otherwise
        # download it).
        geometryCentral = pkgs.stdenv.mkDerivation {
          pname = "geometry-central";
          version = "0-unstable-2026-06-13";
          src = pkgs.fetchFromGitHub {
            owner = "nmwsharp";
            repo = "geometry-central";
            rev = "019669ddabda05e0f71fa3587cfb3c1dadf19cb8";
            fetchSubmodules = true;
            hash = "sha256-TFBicphVJybCGgXHAXitQjifO1PlRgBt7B8/efaZR3M=";
          };
          nativeBuildInputs = [ pkgs.cmake ];
          propagatedBuildInputs = [ pkgs.eigen ];
          cmakeFlags = [ "-DSUITESPARSE=OFF" ];
        };
      in
      {
        devShells.default = pkgs.mkShell {
          buildInputs = with pkgs; [
            gcc
            gnumake
            pkg-config
            pugixml
            glm
            eigen
            geometryCentral
            libGL # OpenGL's headers (the functions are loaded at run time)
            SDL2 # the check's OpenGL context only
            perf
          ];
          shellHook = ''
            echo "Mobius: fast particle physics on curved 2D surfaces"
            echo ""
            echo "  make                                       libmobius.a and mobius-check"
            echo "  ./mobius-check [scene.json] out.png [--gpu] a scene run headless, its timeline printed"
          '';
        };
      }
    );
}
