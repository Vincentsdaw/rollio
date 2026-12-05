use rollio_types::config::ProjectConfig;
use rollio_types::messages::{
    validate_episode_extra_params, EpisodeExtraParams, EpisodeExtraParamsRequest,
    EpisodeExtraParamsResponse,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha1::{Digest, Sha1};
use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Serialize, Deserialize)]
struct PersistedEpisodeExtraParams {
    revision: u64,
    #[serde(default)]
    params: EpisodeExtraParams,
}

#[derive(Debug, Clone)]
pub struct EpisodeExtraParamSnapshot {
    pub revision: u64,
    pub params: EpisodeExtraParams,
}

#[derive(Debug)]
pub struct EpisodeExtraParamsState {
    path: PathBuf,
    revision: u64,
    params: EpisodeExtraParams,
}

impl EpisodeExtraParamsState {
    pub(crate) fn set_session_prompt(&mut self, prompt: String) -> Result<(), String> {
        let mut params = self.params.clone();
        let prompt = prompt.trim();
        if prompt.is_empty() {
            params.remove("prompt");
        } else {
            params.insert("prompt".into(), serde_json::Value::String(prompt.into()));
        }
        validate_episode_extra_params(&params)?;
        self.params = params;
        Ok(())
    }

    pub fn load(config: &ProjectConfig, state_dir: &Path) -> Result<Self, Box<dyn Error>> {
        let path = sidecar_path(config, state_dir)?;
        let persisted = if path.exists() {
            let loaded: PersistedEpisodeExtraParams = serde_json::from_slice(&fs::read(&path)?)?;
            validate_episode_extra_params(&loaded.params)?;
            loaded
        } else {
            PersistedEpisodeExtraParams {
                revision: 0,
                params: EpisodeExtraParams::new(),
            }
        };

        Ok(Self {
            path,
            revision: persisted.revision,
            params: persisted.params,
        })
    }

    pub fn snapshot(&self) -> EpisodeExtraParamSnapshot {
        EpisodeExtraParamSnapshot {
            revision: self.revision,
            params: self.params.clone(),
        }
    }

    pub fn handle_request(
        &mut self,
        request: &EpisodeExtraParamsRequest,
    ) -> EpisodeExtraParamsResponse {
        let response_json = match self.handle_request_inner(request) {
            Ok(response) => response,
            Err(error) => json!({
                "ok": false,
                "type": "episode_extra_params_error",
                "message": error.to_string(),
            })
            .to_string(),
        };
        EpisodeExtraParamsResponse::try_new(&response_json).unwrap_or_else(|error| {
            let fallback = json!({
                "ok": false,
                "type": "episode_extra_params_error",
                "message": error,
            })
            .to_string();
            EpisodeExtraParamsResponse::try_new(&fallback).unwrap_or_default()
        })
    }

    fn handle_request_inner(
        &mut self,
        request: &EpisodeExtraParamsRequest,
    ) -> Result<String, Box<dyn Error>> {
        let value: serde_json::Value = serde_json::from_str(request.as_str())?;
        let action = value
            .get("action")
            .and_then(|value| value.as_str())
            .ok_or("episode extra params request missing action")?;
        match action {
            "get" => Ok(encode_state_json(self.revision, &self.params, true)),
            "replace" => {
                let base_revision = value
                    .get("base_revision")
                    .and_then(|value| value.as_u64())
                    .ok_or("episode extra params replace missing base_revision")?;
                if base_revision != self.revision {
                    return Ok(json!({
                        "ok": false,
                        "type": "episode_extra_params_error",
                        "message": "episode extra params revision conflict",
                        "revision": self.revision,
                        "params": self.params,
                    })
                    .to_string());
                }
                let params_value = value
                    .get("params")
                    .ok_or("episode extra params replace missing params")?;
                let params: EpisodeExtraParams = serde_json::from_value(params_value.clone())?;
                // Merge into the maintained map rather than overwriting it: a
                // partial payload must not silently drop keys it omits (the
                // root cause of action_id/user vanishing mid-session). A JSON
                // `null` value is the explicit "delete this key" signal.
                let mut merged = self.params.clone();
                for (key, value) in params {
                    if value.is_null() {
                        merged.remove(&key);
                    } else {
                        merged.insert(key, value);
                    }
                }
                validate_episode_extra_params(&merged)?;
                self.revision = self.revision.saturating_add(1);
                self.params = merged;
                self.persist()?;
                Ok(encode_state_json(self.revision, &self.params, true))
            }
            _ => Err(format!("unsupported episode extra params action \"{action}\"").into()),
        }
    }

    fn persist(&self) -> Result<(), Box<dyn Error>> {
        if let Some(parent) = self.path.parent() {
            fs::create_dir_all(parent)?;
        }
        let persisted = PersistedEpisodeExtraParams {
            revision: self.revision,
            params: self.params.clone(),
        };
        fs::write(&self.path, serde_json::to_vec_pretty(&persisted)?)?;
        Ok(())
    }
}

pub fn encode_state_json(revision: u64, params: &EpisodeExtraParams, persisted: bool) -> String {
    json!({
        "ok": true,
        "type": "episode_extra_params_state",
        "revision": revision,
        "params": params,
        "persisted": persisted,
    })
    .to_string()
}

pub fn sidecar_path(config: &ProjectConfig, state_dir: &Path) -> Result<PathBuf, Box<dyn Error>> {
    let config_toml = toml::to_string(config)?;
    let mut hasher = Sha1::new();
    hasher.update(config_toml.as_bytes());
    let digest = hasher.finalize();
    let hash = digest
        .iter()
        .take(8)
        .map(|byte| format!("{byte:02x}"))
        .collect::<String>();
    let project = sanitize_component(&config.project_name);
    Ok(state_dir
        .join("episode-extra-params")
        .join(format!("{project}-{hash}.json")))
}

fn sanitize_component(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '-' | '.') {
            out.push(ch);
        } else {
            out.push('_');
        }
    }
    if out.is_empty() {
        "project".into()
    } else {
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rollio_types::config::ProjectConfig;

    #[test]
    fn replace_requires_matching_revision_and_persists() {
        let root = tempfile::tempdir().expect("tempdir");
        let config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("config");
        let mut state = EpisodeExtraParamsState::load(&config, root.path()).expect("load");

        let request = EpisodeExtraParamsRequest::try_new(
            r#"{"action":"replace","base_revision":0,"params":{"person_id":1}}"#,
        )
        .expect("request");
        let response = state.handle_request(&request);
        let value: serde_json::Value = serde_json::from_str(response.as_str()).expect("json");
        assert_eq!(value["type"], "episode_extra_params_state");
        assert_eq!(value["revision"], 1);
        assert_eq!(value["params"]["person_id"], 1);

        let reloaded = EpisodeExtraParamsState::load(&config, root.path()).expect("reload");
        assert_eq!(reloaded.snapshot().revision, 1);
        assert_eq!(reloaded.snapshot().params["person_id"], 1);
    }

    fn test_state(root: &Path) -> EpisodeExtraParamsState {
        let config = include_str!("../../config/config.example.toml")
            .parse::<ProjectConfig>()
            .expect("config");
        EpisodeExtraParamsState::load(&config, root).expect("load")
    }

    fn replace(state: &mut EpisodeExtraParamsState, base_revision: u64, params_json: &str) {
        let request = EpisodeExtraParamsRequest::try_new(&format!(
            r#"{{"action":"replace","base_revision":{base_revision},"params":{params_json}}}"#
        ))
        .expect("request");
        let response = state.handle_request(&request);
        let value: serde_json::Value = serde_json::from_str(response.as_str()).expect("json");
        assert_eq!(value["ok"], true, "replace rejected: {value}");
    }

    #[test]
    fn replace_merges_partial_params_without_dropping_existing_keys() {
        let root = tempfile::tempdir().expect("tempdir");
        let mut state = test_state(root.path());

        replace(&mut state, 0, r#"{"action_id":"a1","user":"alice"}"#);
        // Partial update that only carries person_id must NOT wipe action_id/user.
        replace(&mut state, 1, r#"{"person_id":7}"#);

        let params = state.snapshot().params;
        assert_eq!(params["action_id"], "a1");
        assert_eq!(params["user"], "alice");
        assert_eq!(params["person_id"], 7);
    }

    #[test]
    fn replace_with_null_value_removes_key() {
        let root = tempfile::tempdir().expect("tempdir");
        let mut state = test_state(root.path());

        replace(&mut state, 0, r#"{"action_id":"a1","user":"alice"}"#);
        replace(&mut state, 1, r#"{"user":null}"#);

        let params = state.snapshot().params;
        assert_eq!(params["action_id"], "a1");
        assert!(!params.contains_key("user"), "user should be removed");
    }
}
