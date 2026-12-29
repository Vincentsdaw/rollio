from ..core.types import EvaluationRequest, EvaluatorVerdict, Verdict
from .base import ReviewBackend


class MockBackend(ReviewBackend):
    def __init__(self, *results: EvaluatorVerdict):
        self.results = iter(results)
        self.calls = []

    def evaluate(self, request: EvaluationRequest) -> EvaluatorVerdict:
        self.calls.append(request.phase)
        return next(self.results, EvaluatorVerdict(Verdict.UNKNOWN, "mock_exhausted"))
