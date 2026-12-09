//! `layerforge` command-line entry point.

use clap::Parser;

/// LayerForge 3D print slicer.
///
/// Slicing commands arrive in Phase 9; for now this reports the version.
#[derive(Debug, Parser)]
#[command(version, about, arg_required_else_help = true)]
struct Cli {}

/// Parse the command line. clap prints `--help`/`--version` output and
/// argument errors itself, then exits the process.
fn main() {
    Cli::parse();
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;

    use super::*;

    #[test]
    fn cli_definition_is_valid() {
        Cli::command().debug_assert();
    }

    #[test]
    fn version_flag_is_accepted() {
        let result = Cli::try_parse_from(["layerforge", "--version"]);

        let error = result.expect_err("clap reports --version as an early exit");
        assert_eq!(error.kind(), clap::error::ErrorKind::DisplayVersion);
    }
}
