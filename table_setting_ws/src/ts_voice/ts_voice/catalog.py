"""BT 문장과 미리 만든 음성 파일 사이의 공통 규칙."""

import unicodedata
import re


def spoken_text(text):
    """TTS가 숫자를 영어로 읽지 않도록 음성 입력만 한글 수사로 바꾼다."""
    sino = {'1': '일', '2': '이', '3': '삼'}
    people = {'1': '한', '2': '두', '3': '세'}
    text = re.sub(r'(?<!\d)([123])\s*번', lambda m: sino[m[1]] + ' 번', text)
    return re.sub(r'(?<!\d)([123])\s*명', lambda m: people[m[1]] + ' 명', text)


DEFAULT_SPEECH = {
    'order_ok': '{table}번 테이블 {people}명 세팅 주문을 확인했습니다.',
    'start': '{table}번 테이블 세팅을 시작합니다.',
    'done': '{table}번 테이블 세팅을 완료했습니다.',
    'person_near': '사람이 가까이에 있습니다. 잠시 멈추겠습니다.',
}
ITEMS = {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'}
FALLBACK = '안내 내용을 확인해 주세요.'


def progress_phrases():
    result = {'다시 집어 보겠습니다.', '다시 시도하겠습니다.', '제자리로 돌아갑니다.'}
    for name in ITEMS.values():
        obj = name + ('을' if (ord(name[-1]) - 0xAC00) % 28 else '를')
        result.update((f'{obj} 가지러 갑니다.', f'{obj} 집었습니다.', f'{obj} 놓았습니다.',
                       f'{obj} 집는 중입니다.', f'{obj} 놓는 중입니다.'))
    for table in range(1, 4):
        result.add(f'{table}번 테이블로 갑니다.')
        for seat in range(1, 3):
            result.add(f'{table}번 테이블 {seat}번 자리로 갑니다.')
    return result


def fragments():
    """BT의 여러 자리·물건 도움 요청을 순서 그대로 읽기 위한 조각."""
    result = {'에', '로', '에 없어', '없어', '없습니다.', '식기함에', '식기함에 채워 주세요.',
              '놓지 못했습니다.', '직접 놓아 주세요.', '가는 길이 막혀', '길을 막은 물건을 치우고',
              '시간이 모자라', '놓지 않았습니다.', '작업을 멈췄습니다.', '로봇 팔과 물건을 확인해 주세요.'}
    for table in range(1, 4):
        result.add(f'{table}번 테이블')
    for seat in range(1, 3):
        result.add(f'{seat}번 자리')
    for name in ITEMS.values():
        result.add(name)
        result.add(name + ('을' if (ord(name[-1]) - 0xAC00) % 28 else '를'))
        result.add(name + ('이' if (ord(name[-1]) - 0xAC00) % 28 else '가'))
        result.add(name + ('은' if (ord(name[-1]) - 0xAC00) % 28 else '는'))
    return result


def compose_keys(text, available):
    """문장 전체를 조각으로 덮을 때만 반환한다. 일부 정보만 읽는 것은 금지한다."""
    target = normalize(text)
    keys = sorted((k for k in available if k), key=len, reverse=True)
    paths = {len(target): []}
    for pos in range(len(target) - 1, -1, -1):
        for key in keys:
            end = pos + len(key)
            if target.startswith(key, pos) and end in paths:
                paths[pos] = [key] + paths[end]
                break
    return paths.get(0)


def missing_phrases(speech, available):
    return [text for text in phrases(speech) if normalize(text) not in available]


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
    result = {FALLBACK, '팔을 주행 자세로 접고 출발합니다', '집기 건너뜀', '놓기 건너뜀'} | progress_phrases() | fragments()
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
