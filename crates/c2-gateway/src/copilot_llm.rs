//! Optional local LLM integration (Ollama / llama.cpp / vLLM OpenAI-compatible HTTP endpoint)
//! for the Offline AI Mission Copilot, using zero extra HTTP crates and strict endpoint allowlisting.

use std::time::Duration;

use anyhow::{anyhow, Result};
use serde::{Deserialize, Serialize};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LlmAction {
    pub label: String,
    pub method: String,
    pub endpoint: String,
    #[serde(default)]
    pub body: serde_json::Value,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LlmProposalPayload {
    pub summary: String,
    #[serde(default)]
    pub actions: Vec<LlmAction>,
}

/// Enforces a strict deterministic allowlist so even a misbehaving LLM can only propose
/// recognized OpenFleet tactical endpoints (and every command still requires Ed25519 sign-off).
pub fn is_allowed_copilot_endpoint(method: &str, endpoint: &str) -> bool {
    if !method.eq_ignore_ascii_case("POST") {
        return false;
    }
    matches!(
        endpoint,
        "/api/missions/search"
            | "/api/missions/patrol"
            | "/api/fleet/deploy-relay"
            | "/api/chaos/cellular"
            | "/api/chaos/gps-jamming"
            | "/api/chaos/adsb-intruder"
            | "/api/bases/handoff"
            | "/api/demo/reset"
            | "/api/tasks"
    ) || (endpoint.starts_with("/api/tracks/") && endpoint.ends_with("/assign"))
        || (endpoint.starts_with("/api/drones/") && endpoint.ends_with("/command"))
}

/// Extracts a JSON `LlmProposalPayload` from raw LLM output (handling optional ```json fences).
pub fn parse_llm_proposal_json(raw: &str) -> Result<LlmProposalPayload> {
    let trimmed = raw.trim();
    let candidate = if let Some(start) = trimmed.find('{') {
        let end = trimmed
            .rfind('}')
            .ok_or_else(|| anyhow!("missing closing brace in LLM JSON"))?;
        &trimmed[start..=end]
    } else {
        return Err(anyhow!("no JSON object in LLM response"));
    };
    let mut parsed: LlmProposalPayload = serde_json::from_str(candidate)?;
    parsed
        .actions
        .retain(|a| is_allowed_copilot_endpoint(&a.method, &a.endpoint));
    Ok(parsed)
}

/// Minimal HTTP/1.1 POST helper for local OpenAI-compatible inference endpoints (`http://host:port/path`).
fn parse_http_url(url: &str) -> Result<(String, u16, String)> {
    let rest = url
        .strip_prefix("http://")
        .ok_or_else(|| anyhow!("local LLM endpoint must start with http://"))?;
    let (host_port, path) = match rest.find('/') {
        Some(idx) => (&rest[..idx], rest[idx..].to_string()),
        None => (rest, "/v1/chat/completions".to_string()),
    };
    let (host, port) = match host_port.rsplit_once(':') {
        Some((h, p)) => (h.to_string(), p.parse::<u16>()?),
        None => (host_port.to_string(), 80),
    };
    Ok((host, port, path))
}

/// Queries a local OpenAI-compatible chat-completions server (e.g. Ollama `http://127.0.0.1:11434/v1/chat/completions`)
/// with a strict 4-second timeout so offline fallback stays instant when no LLM server is running.
pub async fn query_local_llm(
    endpoint_url: &str,
    model: &str,
    fleet_context: &str,
    user_prompt: &str,
) -> Result<LlmProposalPayload> {
    let (host, port, path) = parse_http_url(endpoint_url)?;

    let system_prompt = "You are the OpenFleet Offline C2 Mission Copilot. \
Respond ONLY with a single compact JSON object matching: \
{\"summary\":\"concise tactical answer or plan\",\"actions\":[{\"label\":\"...\",\"method\":\"POST\",\"endpoint\":\"...\",\"body\":{}}]}. \
Allowed endpoints: /api/missions/search, /api/missions/patrol, /api/fleet/deploy-relay, \
/api/chaos/cellular, /api/chaos/gps-jamming, /api/chaos/adsb-intruder, /api/bases/handoff, \
/api/tracks/{id}/assign, /api/drones/{id}/command (body {\"action\":\"rtb\"|\"hold\"|\"perch\"|\"land\"}). \
If the operator only asks a status or diagnostic question, return an empty actions array and answer directly from fleet state.";

    let req_body = serde_json::json!({
        "model": model,
        "temperature": 0.1,
        "messages": [
            { "role": "system", "content": system_prompt },
            { "role": "user", "content": format!("LIVE FLEET STATE:\n{fleet_context}\n\nOPERATOR REQUEST:\n{user_prompt}") }
        ]
    });
    let payload_bytes = serde_json::to_vec(&req_body)?;

    let raw_response = tokio::time::timeout(Duration::from_secs(4), async {
        let mut stream = TcpStream::connect((host.as_str(), port)).await?;
        let header = format!(
            "POST {path} HTTP/1.1\r\nHost: {host}:{port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            payload_bytes.len()
        );
        stream.write_all(header.as_bytes()).await?;
        stream.write_all(&payload_bytes).await?;
        stream.flush().await?;

        let mut buf = Vec::with_capacity(8192);
        stream.read_to_end(&mut buf).await?;
        Ok::<Vec<u8>, anyhow::Error>(buf)
    })
    .await
    .map_err(|_| anyhow!("local LLM request timed out after 4s"))??;

    let text = String::from_utf8_lossy(&raw_response);
    let body = text
        .split_once("\r\n\r\n")
        .map(|(_, b)| b)
        .ok_or_else(|| anyhow!("malformed HTTP response from local LLM"))?;

    let envelope: serde_json::Value = serde_json::from_str(body.trim())?;
    let content = envelope
        .pointer("/choices/0/message/content")
        .and_then(|v| v.as_str())
        .ok_or_else(|| anyhow!("missing choices[0].message.content in LLM response"))?;

    parse_llm_proposal_json(content)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copilot_endpoint_allowlist_blocks_arbitrary_paths() {
        assert!(is_allowed_copilot_endpoint("POST", "/api/missions/search"));
        assert!(is_allowed_copilot_endpoint(
            "POST",
            "/api/drones/drone-2/command"
        ));
        assert!(is_allowed_copilot_endpoint(
            "POST",
            "/api/tracks/track-vehicle-1/assign"
        ));
        assert!(!is_allowed_copilot_endpoint(
            "DELETE",
            "/api/entities/nfz-1"
        ));
        assert!(!is_allowed_copilot_endpoint(
            "POST",
            "/api/security/revoke/drone-1"
        ));
        assert!(!is_allowed_copilot_endpoint("GET", "/api/state"));
    }

    #[test]
    fn parse_llm_json_extracts_fenced_and_raw_proposals() {
        let fenced = "```json\n{\"summary\":\"Recall Drone 2 and deploy relay\",\"actions\":[{\"label\":\"Relay\",\"method\":\"POST\",\"endpoint\":\"/api/fleet/deploy-relay\",\"body\":{}},{\"label\":\"Bad\",\"method\":\"DELETE\",\"endpoint\":\"/etc/passwd\",\"body\":{}}]}\n```";
        let parsed = parse_llm_proposal_json(fenced).expect("parse fenced json");
        assert_eq!(parsed.summary, "Recall Drone 2 and deploy relay");
        assert_eq!(parsed.actions.len(), 1);
        assert_eq!(parsed.actions[0].endpoint, "/api/fleet/deploy-relay");
    }
}
