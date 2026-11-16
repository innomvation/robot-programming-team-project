"""BT 문장과 미리 만든 음성 파일 사이의 공통 규칙."""

import unicodedata


DEFAULT_SPEECH = {
    'order_ok': '{table}번 테이블 {people}명 세팅 주문을 확인했습니다.',
    'start': '{table}번 테이블 세팅을 시작합니다.',
    'done': '{table}번 테이블 세팅을 완료했습니다.',
    'person_near': '사람이 가까이에 있습니다. 잠시 멈추겠습니다.',
}
ITEMS = {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'}
FALLBACK = '안내 내용을 확인해 주세요.'


def normalize(text):
    """공백·문장부호 차이만 무시한다. 의미가 다른 문장은 합치지 않는다."""
    text = unicodedata.normalize('NFKC', text)
    return ''.join(ch for ch in text if not ch.isspace() and not unicodedata.category(ch).startswith('P'))


def priority(text, person_near):
    if normalize(text) == normalize(person_near):
        return 0
    if ('놓지 못했습니다' in text or '작업을 멈췄습니다' in text
            or '시간이 모자라' in text or '직접 놓아 주세요' in text):
        return 1
    return 2


def phrases(speech=None):
    """BT 설정의 고정 문장과 단일 자리 도움 요청을 생성한다.

    여러 자리 묶음·중단 이유처럼 가변인 문장은 LIMO의 동적 합성으로 처리한다.
    """
    speech = {**DEFAULT_SPEECH, **(speech or {})}
    result = {FALLBACK}
    for table in range(1, 4):
        for people in range(1, 3):
            for key in ('order_ok', 'start', 'done'):
                if speech.get(key):
                    result.add(speech[key].format(table=table, people=people))
        for seat in range(1, 3):
            for name in ITEMS.values():
                particle = '을' if (ord(name[-1]) - 0xAC00) % 28 else '를'
                result.add(f'{table}번 테이블 {seat}번 자리에 {name}{particle} 놓지 못했습니다. '
                           f'{name}{particle} 직접 놓아 주세요.')
    if speech.get('person_near'):
        result.add(speech['person_near'])
    return sorted(result)


def read_bt_speech(path):
    """PR #45의 config.yaml을 읽어 고정 문장을 실제 BT 설정에 맞춘다."""
    import yaml  # 생성용 데스크탑에서만 필요

    with open(path, encoding='utf-8') as stream:
        return yaml.safe_load(stream)['table_setting']['speech']
