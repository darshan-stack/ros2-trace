import json

import pytest

from ros2_trace import ai_triage
from ros2_trace.core import TraceError


def test_ai_analysis_requires_explicit_api_key_without_network(monkeypatch) -> None:
    monkeypatch.delenv("ROS2_TRACE_AI_API_KEY", raising=False)

    def unexpected_request(*_args, **_kwargs):
        raise AssertionError("network request must not be attempted")

    monkeypatch.setattr(ai_triage, "urlopen", unexpected_request)
    with pytest.raises(TraceError, match="No run data was sent"):
        ai_triage.explain_evidence({"message_count": 10})


def test_ai_request_posts_only_supplied_evidence(monkeypatch) -> None:
    monkeypatch.setenv("ROS2_TRACE_AI_API_KEY", "test-secret")
    monkeypatch.setenv("ROS2_TRACE_AI_BASE_URL", "https://example.test/v1")
    captured = {}

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return None

        def read(self, _limit):
            return b'{"choices":[{"message":{"content":"Check the short interval."}}]}'

    def fake_urlopen(request, timeout):
        captured["url"] = request.full_url
        captured["headers"] = request.headers
        captured["body"] = json.loads(request.data)
        captured["timeout"] = timeout
        return Response()

    monkeypatch.setattr(ai_triage, "urlopen", fake_urlopen)
    supplied = {"message_count": 42, "pointcloud_malformed_count": 2}

    result = ai_triage.explain_evidence(supplied, model="test-model")

    assert captured["url"] == "https://example.test/v1/chat/completions"
    assert captured["timeout"] == 30
    assert captured["body"]["model"] == "test-model"
    assert "42" in captured["body"]["messages"][1]["content"]
    assert "test-secret" in captured["headers"]["Authorization"]
    assert result["explanation"] == "Check the short interval."
    assert result["provider"] == "OpenAI-compatible chat completion API"


def test_analyze_ai_payload_excludes_record_identifiers_and_paths(monkeypatch, capsys) -> None:
    from ros2_trace import cli

    monkeypatch.setattr(
        cli,
        "validate_run",
        lambda _path: {
            "valid": False,
            "errors": ["/private/robot/run/bag.mcap changed"],
            "warnings": ["private robot label"],
        },
    )
    monkeypatch.setattr(
        cli,
        "summarize_mcap",
        lambda _path: {
            "message_count": 9,
            "files": [
                {"topics": [{"name": "/private/robot/lidar", "message_count": 9}]}
            ],
            "log_time_start_ns": 10,
            "log_time_end_ns": 20,
            "path": "/private/run/file.mcap",
        },
    )
    monkeypatch.setattr(
        cli,
        "summarize_pointcloud_mcap",
        lambda _path: {
            "topics": [
                {
                    "name": "/private/robot/lidar",
                    "message_count": 9,
                    "pointcloud_validation": {
                        "decoded_message_count": 8,
                        "malformed_message_count": 1,
                        "issue_message_count": 2,
                        "empty_cloud_count": 3,
                        "frame_id_count": 1,
                        "frame_ids_truncated": False,
                        "frame_ids": ["private_robot_base"],
                    },
                }
            ]
        },
    )
    captured = {}

    def fake_explain(evidence, model):
        captured["evidence"] = evidence
        return {"explanation": "Review the recording."}

    monkeypatch.setattr(cli, "explain_evidence", fake_explain)
    assert cli.main(["analyze", "/private/robot/run", "--ai"]) == 1
    capsys.readouterr()
    sent = json.dumps(captured["evidence"])
    assert "private" not in sent
    assert "lidar" not in sent
    assert "private_robot_base" not in sent
    assert captured["evidence"]["message_count"] == 9
    assert captured["evidence"]["pointcloud_topics"][0]["malformed_count"] == 1
