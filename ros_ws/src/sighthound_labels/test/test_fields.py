"""The label parser and the agreement of sources, on text from nesseler's label photos."""

from sighthound_labels.fields import Reading, agree, ean13_valid, parse

# As printed on the euroline plate of ladder_05 and the Layher label of ladder_01 (label-truth.csv).
EUROLINE = (
    'Alu-Stufenstehleiter 3257708',
    'Stufen 8',
    'max. Nutzlast 150 kg',
    'Leiterlänge 2,05 m',
    'max. Standhöhe 1,85 m',
    'Serien-Nr. 105502',
    'euroline',
)
LAYHER = (
    'Layher',
    'Stufen Stehleiter',
    'Leiter entspricht der DIN EN 131',
    '1043.010 1-teilig',
    'Stufen Anzahl 10',
)
# Layher's strip on a double rung ladder, as the simulator's plate labels print it.
LAYHER_DOUBLE = (
    'Layher',
    'Sprossen Doppelleiter',
    '1041.007 1-teilig',
    'Sprossen Anzahl 7',
    'Leiterlänge 1,95 m',
    'Gewicht 7,8 kg',
    'max. Belastung 150 kg',
    'Nr. 2',
)


def test_a_euroline_plate_gives_maker_type_material_article_steps_length_and_serial():
    assert parse(EUROLINE) == {
        'maker': 'euroline',
        'type': 'stehleiter',
        'material': 'aluminium',
        'steps': '8',
        'length': '2.05 m',
        'serial': '105502',
        'article': '3257708',
    }


def test_a_layher_label_gives_its_dotted_article_number():
    fields = parse(LAYHER)
    assert fields['maker'] == 'Layher'
    assert fields['article'] == '1043.010'
    assert fields['type'] == 'stehleiter'
    assert fields['steps'] == '10'


def test_a_handwritten_number_is_the_inventory_and_the_serial_is_not():
    assert parse(('Nr. 1',))['inventory'] == '1'
    assert 'inventory' not in parse(('Serien-Nr. 105502',))


def test_ean13_check_digits_from_the_photos():
    assert ean13_valid('4003311325080')
    assert ean13_valid('4035209906149')
    assert not ean13_valid('4035209906148')
    assert not ean13_valid('40352099061')


def test_two_sources_confirm_one_is_single_and_a_disagreement_keeps_both_values():
    readings = [
        Reading('rapidocr', ('euroline', 'Stufen 8'), 'L1-003'),
        Reading('model', ('euroline Alu-Stufenstehleiter',), 'L1-004'),
        Reading('tesseract', ('Stufen 9',), 'L1-003'),
    ]
    fields = agree(readings, barcodes=[('4003311325080', 'L1-003'), ('123', 'L1-003')])
    assert fields['maker'].status == 'confirmed'
    assert fields['maker'].sources == ['model', 'rapidocr']
    assert fields['type'].status == 'single'
    assert fields['steps'].status == 'conflict'
    assert fields['steps'].value == '8 / 9'
    assert fields['ean'].value == '4003311325080'
    assert fields['ean'].status == 'single'


def test_common_ocr_slips_still_parse():
    assert parse(('Nt. 1',))['inventory'] == '1'
    assert parse(('Leiternlange 2,65 m',))['length'] == '2.65 m'


def test_the_model_settles_a_disagreement_only_where_an_ocr_engine_agrees():
    readings = [
        Reading('rapidocr', ('Alu-Stufenanlegeleiter 3017813',), 'L6-001'),
        Reading('tesseract', ('Alu-Stufenanlegeleiter 3017818',), 'L6-001'),
        Reading('model', ('Alu-Stufenanlegeleiter 3017818',), 'L6-001'),
    ]
    article = agree(readings)['article']
    assert (article.value, article.status, article.others) == ('3017818', 'confirmed', ['3017813'])
    # Without an engine behind it the model is one voice among others.
    alone = agree([readings[0], Reading('model', ('Alu-Stufenanlegeleiter 3017818',), 'L6-001')])
    assert alone['article'].status == 'conflict'


def test_a_double_ladder_is_a_stepladder_with_its_rungs_length_and_number():
    fields = parse(LAYHER_DOUBLE)
    assert fields == {
        'maker': 'Layher',
        'type': 'stehleiter',
        'article': '1041.007',
        'steps': '7',
        'length': '1.95 m',
        'inventory': '2',
    }


def test_a_maker_misread_by_one_letter_still_counts_and_a_different_word_does_not():
    assert parse(('Lavher',))['maker'] == 'Layher'
    assert parse(('eurolne Alu-Stufenstehleiter',))['maker'] == 'euroline'
    assert 'maker' not in parse(('Hallo', 'Leiter'))
