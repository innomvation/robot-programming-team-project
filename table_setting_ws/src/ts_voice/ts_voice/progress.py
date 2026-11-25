"""PR #45의 /ts/status 진행 사건을 안내로 변환한다. 로봇 명령은 보내지 않는다."""
import re
import json
from ts_voice.catalog import ITEMS


class Progress:
    def __init__(self):
        self.item = None
        self.seat = None

    def feed(self, text):
        m = re.match(r'작업 시작: (\w+) → (table[1-3]_seat[12]) ', text)
        if m:
            self.item, self.seat = m.groups()
        if text.startswith('MISSION_DONE') or text.startswith('주문: '):
            self.item = self.seat = None
        # 쥔 채 자리 변경 시 로그에 기록된 새 자리를 반영한다.
        if '대신' in text and '먼저 놓음' in text:
            seats = re.findall(r'([1-3])번 테이블 ([12])번 자리', text)
            if seats:
                self.seat = f'table{seats[-1][0]}_seat{seats[-1][1]}'
        name = ITEMS.get(self.item)
        obj = name + ('을' if (ord(name[-1]) - 0xAC00) % 28 else '를') if name else None
        if text.startswith('집음: '):
            item = text.split(': ', 1)[1].split()[0]
            name = ITEMS.get(item)
            if name:
                return name + ('을' if (ord(name[-1]) - 0xAC00) % 28 else '를') + ' 집었습니다.'
        if text.startswith('작업 성공: ') and obj:
            return f'{obj} 놓았습니다.'
        if text.startswith('작업 실패: ') and '다시 시도 ' in text:
            return '다시 시도하겠습니다.'
        if text.startswith('이동: home '):
            return '제자리로 돌아갑니다.'
        if text.startswith('이동: ') and '경유점' not in text:
            if re.match(r'이동: holder(?:_[ab])? ', text) and obj:
                return f'{obj} 가지러 갑니다.'
            if text.startswith('이동: seat ') and self.seat:
                table, seat = re.fullmatch(r'table([1-3])_seat([12])', self.seat).groups()
                return f'{table}번 테이블 {seat}번 자리로 갑니다.'
        return None


class DemoProgress:
    """현장 demo_runner의 JSON 상태. 단계 진입과 명시적 성공만 사용한다."""
    def __init__(self):
        self.transition = None
        self.last_result = None
        self.previous_message = ''
        self.running = False

    def feed(self, raw):
        try:
            d = json.loads(raw)
        except (ValueError, TypeError):
            return []
        if not isinstance(d, dict):
            return []
        state, step, item = d.get('state'), d.get('step'), d.get('item')
        message = str(d.get('message', ''))
        key = (state, step, item)
        result = (key, d.get('result'), message)
        out = []
        if state == 'running' and not self.running:
            table, people = d.get('table'), d.get('people')
            if table in (1, 2, 3) and people in (1, 2):
                out.append(f'{table}번 테이블 {people}명 세팅 주문을 확인했습니다.')
        name = ITEMS.get(item)
        obj = name + ('을' if (ord(name[-1]) - 0xAC00) % 28 else '를') if name else None
        if state == 'running' and key != self.transition:
            if step == 'holder' and obj:
                out.append(f'{obj} 가지러 갑니다.')
            elif step == 'pick' and obj and '건너뜀' not in message:
                out.append(f'{obj} 집는 중입니다.')
            elif step == 'table':
                # 현장 실행기는 팔 clear 후 최종 결과 전에 이동을 시작할 수 있다.
                # table 진입만으로 집기 성공을 추측하지 않는다.
                if d.get('table') in (1, 2, 3):
                    out.append(f'{d["table"]}번 테이블로 갑니다.')
            elif step == 'place' and obj and '건너뜀' not in message:
                out.append(f'{obj} 놓는 중입니다.')
            elif step == 'home':
                out.append('제자리로 돌아갑니다.')
        if (state == 'running' and result != self.last_result and d.get('result') == 'ok'
                and message.endswith('놓음') and obj):
            out.append(f'{obj} 놓았습니다.')
        self.transition, self.last_result = key, result
        self.previous_message = message
        self.running = state == 'running'
        return out
