use clap::{Args, Parser, Subcommand};
use rollio_types::config::ProjectConfig;
use std::error::Error;
use std::path::PathBuf;

pub const DEFAULT_PROJECT_CONFIG_PATH: &str = "/etc/rollio/config.toml";

pub fn default_project_config_path() -> PathBuf {
    PathBuf::from(DEFAULT_PROJECT_CONFIG_PATH)
}

#[derive(Debug, Parser)]
#[command(name = "rollio")]
#[command(about = "Rollio orchestration CLI")]
#[command(version = rollio_build_info::VERSION, long_version = rollio_build_info::LONG_VERSION)]
pub struct Cli {
    #[command(subcommand)]
    pub command: Command,
}

#[derive(Debug, Subcommand)]
pub enum Command {
    Collect(CollectArgs),
    Setup(SetupArgs),
}

#[derive(Debug, Clone, Args)]
pub struct CollectArgs {
    /// Check dataset compatibility and print resume counters, then exit before starting services.
    #[arg(long)]
    pub check_resume: bool,
    /// Default language instruction for episodes recorded in this session.
    #[arg(long, allow_hyphen_values = true)]
    pub episode_prompt: Option<String>,
    #[arg(
        short = 'c',
        long = "config",
        value_name = "PATH",
        conflicts_with = "config_inline",
        help = "TOML config path. Defaults to /etc/rollio/config.toml when omitted."
    )]
    pub config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    pub config_inline: Option<String>,
}

impl CollectArgs {
    pub fn load_project_config(&self) -> Result<ProjectConfig, Box<dyn Error>> {
        if let Some(config_path) = &self.config {
            return Ok(ProjectConfig::from_file(config_path)?);
        }
        if let Some(config_inline) = &self.config_inline {
            return Ok(config_inline.parse::<ProjectConfig>()?);
        }

        let default_path = default_project_config_path();
        ProjectConfig::from_file(&default_path).map_err(|error| {
            format!(
                "failed to load default collect config {} \
                 (override with --config or --config-inline): {error}",
                default_path.display()
            )
            .into()
        })
    }
}

#[derive(Debug, Clone, Args)]
pub struct SetupArgs {
    #[arg(
        short = 'c',
        long = "config",
        value_name = "PATH",
        conflicts_with = "config_inline"
    )]
    pub config: Option<PathBuf>,
    #[arg(long, value_name = "TOML", conflicts_with = "config")]
    pub config_inline: Option<String>,
    #[arg(
        short = 'o',
        long,
        value_name = "PATH",
        help = "Output config path. Defaults to /etc/rollio/config.toml."
    )]
    pub output: Option<PathBuf>,
    #[arg(long)]
    pub accept_defaults: bool,
    /// Inject simulated `rollio-device-pseudo` devices during discovery.
    /// The controller passes this value to the pseudo driver as `--count`;
    /// the driver expands it to that many pseudo cameras and pseudo arms.
    #[arg(long = "sim-pseudo", default_value_t = 0)]
    pub sim_pseudo: usize,
}

impl SetupArgs {
    pub fn load_project_config(&self) -> Result<Option<ProjectConfig>, Box<dyn Error>> {
        if let Some(config_path) = &self.config {
            return Ok(Some(ProjectConfig::from_file(config_path)?));
        }
        if let Some(config_inline) = &self.config_inline {
            return Ok(Some(config_inline.parse::<ProjectConfig>()?));
        }
        Ok(None)
    }

    pub fn output_path(&self) -> PathBuf {
        self.output
            .clone()
            .unwrap_or_else(default_project_config_path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn setup_args_with_output(output: Option<PathBuf>) -> SetupArgs {
        SetupArgs {
            config: None,
            config_inline: None,
            output,
            accept_defaults: false,
            sim_pseudo: 0,
        }
    }

    #[test]
    fn setup_output_defaults_to_etc_rollio_config() {
        let args = setup_args_with_output(None);
        assert_eq!(args.output_path(), PathBuf::from("/etc/rollio/config.toml"));
    }

    #[test]
    fn setup_output_honors_explicit_path() {
        let explicit = PathBuf::from("config.toml");
        let args = setup_args_with_output(Some(explicit.clone()));
        assert_eq!(args.output_path(), explicit);
    }
}
