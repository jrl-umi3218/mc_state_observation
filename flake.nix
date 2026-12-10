{
  description = "State observers for mc_rtc";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";

    ccache-trigger.follows = "mc-rtc-nix/ccache-trigger";
  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkMcRtcModule inputs (
      { lib, ... }:
      let
        cppStandards = [
          "17"
          "20"
        ];
        mkCppOverlay = std: _final: prev: {
          mc-state-observation = prev.mc-state-observation.overrideAttrs {
            cmakeFlags = prev.mc-state-observation.cmakeFlags ++ [ "-DCMAKE_CXX_STANDARD=${std}" ];
          };
        };
      in
      {
        mc-rtc-nix = {
          overlays.ccache = inputs.ccache-trigger.value;
        };

        flakoboros = {
          extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
          overrideAttrs.mc-state-observation =
            { drv-prev, pkgs-final, ... }:
            {
              src = lib.cleanSource ./.;
              buildInputs = (drv-prev.buildInputs or [ ]) ++ [
                pkgs-final.jrl-cmakemodules
              ];
              nativeBuildInputs = (drv-prev.nativeBuildInputs or [ ]) ++ [
                pkgs-final.ninja
              ];
              cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
                "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
                "-GNinja"
              ];
            };
          overrideAttrs.state-observation =
            { pkgs-final, ... }:
            {
              src = pkgs-final.fetchFromGitHub {
                owner = "jrl-umi3218";
                repo = "state-observation";
                tag = "v1.8.0";
                hash = "sha256-VleQg/5aF+xUBETU41aVTInALmhpxah+YA6G6hOS4f8=";
              };
            };
        };
      }
    );
}
