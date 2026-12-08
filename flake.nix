{
  description = "Mobius - fast particle physics on curved 2D surfaces";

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
        pugixmlWasm = wasmLibrary {
          pname = "pugixml";
          inherit (pkgs.pugixml) src;
        };
      in
      {
        packages = {
          inherit pugixmlWasm;
        };

        devShells.default = pkgs.mkShell {
          buildInputs = with pkgs; [
            gcc
            gnumake
            pkg-config
            pugixml
            glm
            perf

            # WebAssembly (make wasm): the compiler, and Node to run the check
            emscripten
            nodejs
          ];
          # Where make wasm finds the libraries built for the web, and the
          # header-only ones.
          PUGIXML_WASM = pugixmlWasm;
          GLM_INCLUDE = "${pkgs.glm}/include";
          shellHook = emCache "$HOME/.cache/mobius-emscripten" + ''
            echo "Mobius: fast particle physics on curved 2D surfaces"
            echo ""
            echo "  make                                libmobius.a and mobius-check"
            echo "  ./mobius-check [scene.json] out.png a scene run headless, its timeline printed"
            echo "  tools/compare.sh [base]             every scene's timeline against a base commit's"
            echo "  make wasm                           the same for the web: node mobius-check.js ..."
          '';
        };
      }
    );
}
