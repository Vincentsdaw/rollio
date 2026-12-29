from pathlib import Path
from typing import Annotated, Literal
from urllib.parse import urlsplit

from pydantic import BaseModel, ConfigDict, Field, model_validator

from .types import ARRANGE, POUR, Mode, SubtaskNotReadyError

CONFIG = Path(__file__).resolve().parents[1] / "configs"
Probability = Annotated[float, Field(ge=0, le=1)]
Text = Annotated[str, Field(min_length=1)]
BOOK = {"upright_leaning", "in_progress", "bad_placement", "insufficient_evidence"}
CUP = {"on_coaster", "edge_or_outside", "in_progress", "insufficient_evidence"}


class Strict(BaseModel):
    model_config = ConfigDict(
        extra="forbid", strict=True, allow_inf_nan=False, str_strip_whitespace=True, frozen=True
    )


class Versioned(Strict):
    schema_version: Annotated[int, Field(ge=1, le=1)]


class Calibration(Strict):
    status: Literal["PENDING_CALIBRATION", "calibrated"]
    temperature: float = Field(gt=0)
    alpha_max_false_success_rate: float = Field(gt=0, lt=1)
    tau_ok: Probability | None
    tau_esc: Probability | None
    fallback_choice_min_confidence: float = Field(gt=0.5, le=1)
    fallback_noul_true_min: float = Field(gt=0.5, le=1)
    fallback_noul_false_max: float = Field(ge=0, lt=0.5)
    bbox_min_confidence: float = Field(gt=0, le=1)

    @model_validator(mode="after")
    def thresholds(self):
        if self.status == "calibrated" and (
            self.tau_ok is None
            or self.tau_ok <= 0.5
            or (self.tau_esc is not None and self.tau_esc >= self.tau_ok)
        ):
            raise ValueError("invalid calibrated thresholds")
        return self


def check_url(url, schemes):
    p = urlsplit(url)
    if (
        p.scheme not in schemes
        or not p.hostname
        or p.username is not None
        or p.query
        or p.fragment
        or p.port == 0
    ):
        raise ValueError("invalid service URL")
    return p


class EvaluatorConfig(Versioned):
    backend: Literal["deepseek", "jev_api", "valen_4b_zeroshot", "valen_4b_calib"] = (
        "valen_4b_zeroshot"
    )
    provider: Literal["valen_http_systemone"]
    mode: Literal["local_gguf", "remote"]
    base_url: Text
    endpoint: Literal["/v1/systemone"]
    model: Text
    model_sha256: str = Field(pattern=r"^(PENDING_AFTER_LORA_EXPORT|[a-f0-9]{64})$")
    timeout_s: float = Field(gt=0)
    max_concurrent_questions: int = Field(ge=5, le=6)
    follow_redirects: bool
    calibration: Calibration

    @model_validator(mode="after")
    def http(self):
        p = check_url(self.base_url, ("http", "https"))
        if (
            self.follow_redirects
            or p.path not in ("", "/")
            or (self.mode == "local_gguf" and p.hostname not in ("127.0.0.1", "localhost", "::1"))
        ):
            raise ValueError("unsafe evaluator URL or redirects")
        return self


class Tool(Strict):
    enabled: bool
    policy_ref: Text
    allow_modes: list[Mode] = Field(min_length=1)
    live_ready: bool
    blocked_reason: str


class Tools(Versioned):
    tools: dict[str, Tool]


class Choice(Strict):
    type: Literal["choice"]
    instructions: Text
    criteria: dict[str, Text]


class Noul(Strict):
    type: Literal["noul"]
    instructions: Text


class Box(Strict):
    type: Literal["bbox"]
    instructions: Text
    image: int = Field(ge=0, le=0)


class Contract(Strict):
    stable_s: float = Field(ge=3)
    allow_auto_commit: bool
    phase: Literal["arrange_verify", "pour_verify"]
    questions: dict[str, Choice | Noul | Box] = Field(max_length=6)
    status: Text = "ready"


class Contracts(Versioned):
    arrange_book_and_cup: Contract
    pour_water_into_cup: Contract


class Branch(Strict):
    profile: Literal["h50-aligned", "h50-trained-rtc"]
    exp_name: Text
    prompt: Text
    policy_url: Text
    checkpoint_step: Annotated[int, Field(ge=0)] | None

    @model_validator(mode="after")
    def check(self):
        if self.policy_url != "PENDING_POLICY_URL":
            check_url(self.policy_url, ("ws", "wss"))
        if (
            self.profile == "h50-trained-rtc"
            and self.checkpoint_step is not None
            and self.checkpoint_step <= 20000
        ):
            raise ValueError("training RTC requires post-fork checkpoint")
        return self


class H50(Strict):
    dataset: Text
    selected: Literal["PENDING_CHECKPOINT", "control", "training_rtc"]
    control: Branch
    training_rtc: Branch

    def selected_branch(self) -> Branch:
        if self.selected == "PENDING_CHECKPOINT":
            raise SubtaskNotReadyError(self.selected)
        branch = getattr(self, self.selected)
        if branch.checkpoint_step is None or "PENDING" in branch.model_dump_json():
            raise SubtaskNotReadyError("PENDING H50 URL/checkpoint")
        return branch


class PourPolicy(Strict):
    policy_url: Text
    checkpoint: Text
    handoff_pose: Text


class Policies(Versioned):
    book_cup_h50_pending: H50
    pour_water_pending: PourPolicy


class Config(Strict):
    evaluator_valen: EvaluatorConfig
    task_tools: Tools
    task_contracts: Contracts
    policies: Policies

    @model_validator(mode="after")
    def cross_check(self):
        tools = self.task_tools.tools
        if {k: t.policy_ref for k, t in tools.items()} != {
            ARRANGE: "book_cup_h50_pending",
            POUR: "pour_water_pending",
        }:
            raise ValueError("unknown tool or policy")
        if tools[POUR].enabled or tools[POUR].live_ready or tools[POUR].allow_modes != ["prepare"]:
            raise ValueError("pour stub only supports disabled prepare mode")
        h = self.policies.book_cup_h50_pending
        if (h.control.profile, h.training_rtc.profile) != ("h50-aligned", "h50-trained-rtc"):
            raise ValueError("wrong H50 profile")
        a, p = self.task_contracts.arrange_book_and_cup, self.task_contracts.pour_water_into_cup
        q = a.questions
        if (
            (a.phase, p.phase) != ("arrange_verify", "pour_verify")
            or not p.status.startswith("PENDING")
            or p.questions
            or p.allow_auto_commit
        ):
            raise ValueError("pour verification is PENDING")
        if (
            {k: v.type for k, v in q.items()}
            != {
                "book_status": "choice",
                "cup_status": "choice",
                "bimanual_safe_clear": "noul",
                "cup_box": "bbox",
                "coaster_box": "bbox",
            }
            or set(q["book_status"].criteria) != BOOK
            or set(q["cup_status"].criteria) != CUP
        ):
            raise ValueError("invalid arrange questions")
        return self

    def require_mode(self, mode: Mode):
        if mode not in ("prepare", "dry", "shadow", "live"):
            raise ValueError("unknown mode")
        tools = self.task_tools.tools
        if mode == "live":
            if "PENDING" in self.model_dump_json() or any(
                not t.enabled or not t.live_ready or mode not in t.allow_modes
                for t in tools.values()
            ):
                raise SubtaskNotReadyError("live blocked: PENDING or disabled/unready tool")
            raise SubtaskNotReadyError("pouring and autonomous handoff are stubs")
        if mode not in tools[ARRANGE].allow_modes or not tools[ARRANGE].enabled:
            raise SubtaskNotReadyError("arrange disabled")


def load_config(directory: Path = CONFIG, mode: Mode = "prepare") -> Config:
    config = Config(
        **{
            key: field.annotation.model_validate_json((directory / f"{key}.json").read_bytes())
            for key, field in Config.model_fields.items()
        }
    )
    config.require_mode(mode)
    return config
