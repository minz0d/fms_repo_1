"""Signal merger rules: Main Control decides, the camera can only be more cautious."""

from signal_merge import camera_light, heads_of, merge

FMS = {'TL-W': 'GREEN', 'TL-N': 'RED', 'TL-E': 'RED'}


def test_main_control_alone_decides():
    assert merge(FMS, {}, True, False) == (FMS, 'main_control', False)


def test_a_red_camera_light_overrides_a_green_head():
    heads, source, differs = merge(FMS, {'TL-W': 'RED'}, True, True)
    assert heads == {'TL-W': 'RED', 'TL-N': 'RED', 'TL-E': 'RED'}
    assert source == 'main_control+camera' and differs


def test_a_green_camera_light_never_releases_a_red_head():
    heads, _, differs = merge({'TL-W': 'RED'}, {'TL-W': 'GREEN'}, True, True)
    assert heads == {'TL-W': 'RED'} and differs


def test_agreement_is_not_a_disagreement():
    heads, _, differs = merge(FMS, {'TL-W': 'GREEN'}, True, True)
    assert heads == FMS and not differs


def test_without_main_control_the_camera_decides():
    assert merge(FMS, {'TL-W': 'YELLOW'}, False, True) == (
        {'TL-W': 'YELLOW'},
        'camera',
        False,
    )


def test_without_either_nothing_is_sent():
    assert merge(FMS, {'TL-W': 'RED'}, False, False) == ({}, '', False)


def test_parsing_ignores_unknown_states_and_bad_text():
    assert heads_of('{"heads": {"TL-W": "green", "TL-N": "UNKNOWN"}}') == {
        'TL-W': 'GREEN'
    }
    assert heads_of('not json') == {} and heads_of('[1]') == {}
    assert camera_light({'a': 'GREEN', 'b': 'RED'}) == 'RED'
