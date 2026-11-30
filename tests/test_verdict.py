from roboharness_evo.eval.verdict import Verdict, combine


def test_infeasible_dominates_everything():
    assert combine([Verdict.PASS, Verdict.FAIL, Verdict.INFEASIBLE]) is Verdict.INFEASIBLE


def test_unassessable_beats_fail():
    assert combine([Verdict.FAIL, Verdict.UNASSESSABLE]) is Verdict.UNASSESSABLE


def test_fail_beats_degraded():
    assert combine([Verdict.DEGRADED, Verdict.FAIL]) is Verdict.FAIL


def test_exit_codes_are_distinct():
    codes = {v.exit_code for v in Verdict}
    assert len(codes) == len(Verdict)


def test_only_pass_does_not_block():
    assert Verdict.PASS.blocks_shipping is False
    for verdict in (Verdict.FAIL, Verdict.DEGRADED, Verdict.INFEASIBLE, Verdict.UNASSESSABLE):
        assert verdict.blocks_shipping is True
