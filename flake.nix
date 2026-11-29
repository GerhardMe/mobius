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

        # Emscripten wants a writable cache: its prebuilt one copied out of
        # the store (else the system libraries would be built again).
        emCache = dir: ''
          export EM_CACHE=${dir}
          if [ ! -d "$EM_CACHE" ]; then
            mkdir -p "$EM_CACHE"
            cp -r ${pkgs.emscripten}/share/emscripten/cache/. "$EM_CACHE"
            chmod -R u+w "$EM_CACHE"
          fi
        '';

        # A library built for WebAssembly by emcmake (the same sources as
        # the native build's), threads on (-pthread: every object linked
        # into a threaded program must be built so).
        wasmLibrary =
          {
            pname,
            src,
            cmakeFlags ? [ ],
          }:
          pkgs.stdenv.mkDerivation {
            inherit pname src;
            version = "wasm";
            nativeBuildInputs = with pkgs; [
              cmake
              emscripten
            ];
            dontUseCmakeConfigure = true;
            configurePhase = emCache "$TMPDIR/em-cache" + ''
              emcmake cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
                -DCMAKE_CXX_FLAGS="-pthread" -DCMAKE_C_FLAGS="-pthread" \
                -DCMAKE_INSTALL_PREFIX=$out ${pkgs.lib.concatStringsSep " " cmakeFlags}
            '';
            buildPhase = "cmake --build build -j$NIX_BUILD_CORES";
            installPhase = "cmake --install build";
          };
        geometryCentralWasm = wasmLibrary {
          pname = "geometry-central";
          inherit (geometryCentral) src;
          cmakeFlags = [
            "-DSUITESPARSE=OFF"
            "-DGC_EIGEN_LOCATION=${pkgs.eigen}/include/eigen3"
          ];
        };
        pugixmlWasm = wasmLibrary {
          pname = "pugixml";
          inherit (pkgs.pugixml) src;
        };
      in
      {
        packages = {
          inherit geometryCentralWasm pugixmlWasm;
        };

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

            # WebAssembly (make wasm): the compiler, Node to run the check
            emscripten
            nodejs
          ];
          # Where make wasm finds the libraries built for the web, and the
          # header-only ones.
          GC_WASM = geometryCentralWasm;
          PUGIXML_WASM = pugixmlWasm;
          EIGEN_INCLUDE = "${pkgs.eigen}/include/eigen3";
          GLM_INCLUDE = "${pkgs.glm}/include";
          shellHook = emCache "$HOME/.cache/mobius-emscripten" + ''
            echo "Mobius: fast particle physics on curved 2D surfaces"
            echo ""
            echo "  make                                       libmobius.a and mobius-check"
            echo "  ./mobius-check [scene.json] out.png [--gpu] a scene run headless, its timeline printed"
            echo "  make wasm                                  the same for the web (CPU): node mobius-check.js ..."
          '';
        };
      }
    );
}
