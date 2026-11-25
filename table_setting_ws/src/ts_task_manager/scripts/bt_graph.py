#!/usr/bin/env python3
"""BT XML → graphviz 그림 (발표용). 사용: bt_graph.py [출력 PNG] [--outcome 출력 PNG]
기본: docs/assets/bt-ppa.png (전체 + set_one_item + at_holder), docs/assets/bt-ppa-outcome.png (task_outcome).
SubTree 는 펼치지 않고 폴더 모양 상자로 그리고, 그 서브트리를 옆 묶음(cluster)으로 따로 그린다.
기호: → Sequence, ? Fallback, R→ ReactiveSequence, R? ReactiveFallback, 타원 = 조건, 상자 = 행동."""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.realpath(__file__))
TREES = os.path.join(HERE, '..', 'scenarios', 'table_setting')
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..', '..'))
CONTROL = {'Sequence': 'Sequence', 'Fallback': 'Fallback', 'ReactiveSequence': 'Reactive Sequence', 'ReactiveFallback': 'Reactive Fallback',
           'ForEachTask': 'ForEach (작업마다)'}
DECOR = {'ForceSuccess': 'ForceSuccess\n(실패해도 다음 단계로)', 'Inverter': 'Inverter (NOT)', 'RetryUntilSuccessful': 'Retry\n(빠진 것 있으면 다시)'}
SUBFIG = {'set_one_item': '②', 'pick_side': '③', 'at_holder': '④', 'at_seat': '④ 와 같은 모양', 'task_outcome': '⑤'}
CONDS = {'OrderReceived', 'AllSeatsDone', 'NoEStop', 'BatteryOk', 'WaitPersonClear', 'ItemAtSeat', 'Holding', 'AtStation', 'NearStation',
         'UseMethod', 'TaskSucceeded', 'MissionAborted', 'HoldingIs', 'AttemptsLeft', 'RetryAllowed', 'FailedAt', 'SeatBlocked',
         'SeatGaveUp', 'LastFindAbsent', 'ItemEmpty', 'IsProbe', 'OtherWorkLeft', 'OtherSeatWantsItem', 'TimeEnough', 'AlwaysFailure', 'CanDefer', 'ReachHere'}
# 조건·행동 이름을 발표용 한국어로 (없으면 XML 이름 그대로)
KO = {'OrderReceived': '주문 받음?', 'AllSeatsDone': '모든 자리 완료?', 'NoEStop': '비상 정지 아님?', 'BatteryOk': '배터리 OK?',
      'WaitPersonClear': '사람 없음? (있으면 대기)', 'ItemAtSeat': '이미 놓임?', 'Holding': '쥐고 있음?\n(떨어뜨림 감지)', 'AtStation': '이미 옆에 서 있음?',
      'NearStation': '출발점엔 왔나?', 'SortQueue': '남은 순서 정렬', 'CheckAndRequeue': '완료 확인\n(빠진 것 다시 넣기)', 'SafeArm': '팔 접기',
      'ReportDone': '결과 보고·음성 안내', 'FindObject': '찾기', 'PickObject': '집기', 'PlaceObject': '놓기', 'ClearCostmap': 'costmap 비우기',
      'AlwaysFailure': '실패', 'NoteResult': '세계 모델 고치기', 'DropLowPriority': '낮은 우선순위 뺌', 'TaskSucceeded': '성공?',
      'MissionAborted': '중단?', 'AttemptsLeft': '시도 남음?', 'RetryAllowed': '바로 다시 가능?', 'SeatBlocked': '자리 막힘?',
      'SeatGaveUp': '막힌 자리 마지막도 실패?', 'LastFindAbsent': '식기함에 없음?', 'ItemEmpty': '물건 다 떨어짐?', 'IsProbe': '확인 시도?',
      'OtherSeatWantsItem': '쥔 물건 필요한\n다른 자리?', 'TimeEnough': '남은 시간 충분?', 'CanDefer': '미뤄도 되나?\n(아직 안 미룸, 다른 일 남음)',
      'Relocalize': '위치 다시 맞추기\n+ 가구 다시 찾기', 'ReachHere': '① 지금 옆면에서\n팔 닿음?',
      'ChooseSide': '닿는 옆면 고르기\n(② 반대 긴 · ③ 위 · ④ 아래)\n판은 LIMO 왼편', 'WaitFor': '기다리기\n(block_wait_s)'}
VAL = {'normal': '보통', 'reapproach': '물러났다 다시', 'next_candidate': '다음 후보', 'holder': '식기함', 'seat': '자리', 'home': '홈',
       'back': '30 cm 물러나기', 'holder_back': '경유점', 'holder_opposite': '식기함 반대쪽', 'seat_opposite': '자리 반대쪽',
       'unfolded': '펴져 있으면', 'yes': '쥠', 'unknown': '모름', 'item': '다른 물건', 'station_holder': '식기함 옆에 못 섬'}


def leaf_label(el):
    tag, a = el.tag, el.attrib
    base = KO.get(tag, tag)
    arg = a.get('target') or a.get('method') or a.get('what') or a.get('do') or a.get('state') or a.get('differ') or a.get('stage') or a.get('when')
    if tag == 'GoTo':
        return f'Nav2 → {VAL.get(arg, arg)}'
    if tag == 'Park':
        return f'옆면 따라 주차\n({VAL.get(arg, arg)})'
    if tag == 'UseMethod':
        return f'방법 「{VAL.get(arg, arg)}」\n써도 되나?'
    if tag == 'StationFailed':
        return '실패 기록\n(→ 미룸·포기는 결과 처리가)'
    if tag == 'Decide':
        return f'결정: {arg}'
    if tag == 'HoldingIs':
        return f'쥠 상태 = {VAL.get(arg, arg)}?'
    if tag == 'FailedAt':
        return f'실패 단계 = {VAL.get(arg, arg)}?'
    if tag == 'OtherWorkLeft':
        return {'seat': '다른 자리 작업 남음?', 'item': '다른 물건 작업 남음?'}.get(arg, '남은 작업 있음?')
    if tag == 'SafeArm' and arg:
        return '팔 접기\n(펴져 있으면)'
    if tag in ('AtStation', 'WaitPersonClear', 'NearStation') and arg:
        return f'{base}\n[{VAL.get(arg, arg)}]'
    return base


class G:
    def __init__(self):
        self.lines, self.n = [], 0

    def node(self, label, **attr):
        self.n += 1
        name = f'n{self.n}'
        lab = label.replace('"', '\\"').replace('\n', '\\n')
        extra = ''.join(f' {k}="{v}"' for k, v in attr.items())
        self.lines.append(f'  {name} [label="{lab}"{extra}];')
        return name

    def edge(self, a, b):
        self.lines.append(f'  {a} -> {b};')

    def walk(self, el):
        tag = el.tag
        if tag == 'SubTree':
            sid = el.attrib["ID"]
            return self.node(f'SubTree: {sid}\n(그림 {SUBFIG.get(sid, "아래")})', shape='folder', style='filled', fillcolor='#e8e8e8')
        if tag in CONTROL:
            label = CONTROL[tag] + ('\n' + el.attrib['label'] if el.attrib.get('label') else '')
            color = {'Fallback': '#fde2c4', 'ReactiveFallback': '#f9b97a', 'ReactiveSequence': '#9fd0f5', 'Sequence': '#d7ebfa'}.get(tag, '#e2d4f5')
            pen = '2.5' if tag.startswith('Reactive') else '1'
            me = self.node(label, shape='box', style='filled,rounded', fillcolor=color, penwidth=pen)
        elif tag in DECOR:
            me = self.node(DECOR[tag], shape='hexagon', style='filled', fillcolor='#eeeeee')
        elif tag in CONDS:
            me = self.node(leaf_label(el), shape='ellipse', style='filled', fillcolor='#d9f2d0')
        else:
            me = self.node(leaf_label(el), shape='box', style='filled', fillcolor='#ffffff')
        for c in el:
            self.edge(me, self.walk(c))
        return me


def tree_root(name):
    return ET.parse(os.path.join(TREES, f'{name}.xml')).getroot().find('BehaviorTree')[0]


def render(names, out, title, legend=False):
    g = G()
    body = []
    for i, nm in enumerate(names):
        g.lines = []
        top = g.node(f'{nm}.xml', shape='plaintext', fontsize='18')
        g.edge(top, g.walk(tree_root(nm)))
        body.append(f' subgraph cluster_{i} {{\n  label=""; color="#bbbbbb";\n' + '\n'.join(g.lines) + '\n }')
    if legend:
        title += ('\\n\\n[읽는 법]  Sequence = 왼쪽부터 차례로, 하나라도 실패하면 멈춤   |   Fallback = 왼쪽부터 시도, 하나라도 성공하면 끝'
                  '   |   Reactive Sequence (굵은 테두리) = 매 tick 왼쪽 조건부터 다시 확인, 조건이 깨지면 하던 행동을 멈춤'
                  '\\n초록 타원 = 조건 (예/아니오)   |   흰 상자 = 행동   |   회색 육각형 = 데코레이터 (자식 결과를 바꿈)'
                  '   |   폴더 = SubTree (다른 그림에 펼침)   |   ForceSuccess = 안이 실패해도 다음 단계(팔 정리·결과 보고)로 넘어가게 함')
    dot = ('digraph BT {\n graph [rankdir=TB, fontname="Noto Sans CJK KR", labelloc=t, fontsize=20, label="' + title +
           '", nodesep=0.15, ranksep=0.35, ordering=out];\n node [fontname="Noto Sans CJK KR", fontsize=11];\n edge [arrowsize=0.6];\n'
           + '\n'.join(body) + '\n}\n')
    with open(out.replace('.png', '.dot'), 'w') as f:
        f.write(dot)
    subprocess.run(['dot', '-Tpng', '-Gdpi=110', '-o', out, out.replace('.png', '.dot')], check=True)
    os.remove(out.replace('.png', '.dot'))
    print(out)


def stack(parts, out):
    """서브트리 그림을 위아래로 붙인다 (슬라이드에 넣기 쉽게 가로 길이를 줄임)."""
    from PIL import Image
    ims = [Image.open(p) for p in parts]
    w, h = max(i.width for i in ims), sum(i.height for i in ims)
    canvas = Image.new('RGB', (w, h), 'white')
    y = 0
    for i in ims:
        canvas.paste(i, ((w - i.width) // 2, y))
        y += i.height
    canvas.save(out)
    for p in parts:
        os.remove(p)
    print(out, canvas.size)


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, 'docs', 'assets', 'bt-ppa.png')
    parts = []
    for i, (nm, title) in enumerate([
            ('table_setting', '① 목표 「모든 자리 완료」 (매 tick 비상 정지·배터리 확인, 사람 도움 요청 없음)'),
            ('set_one_item', '② 작업 하나 「물건이 자리에 놓임」 (집기 방법 = Fallback 자식)'),
            ('pick_side', '③ 「찾기 → 닿는 옆면에서 집기」 (물건 위치 시나리오 ①~④, 간격 다시 줄이지 않음)'),
            ('at_holder', '④ 「식기함 옆에 서기」 (at_seat.xml 도 같은 모양)')]):
        part = out.replace('.png', f'-{i}.png')
        render([nm], part, title, legend=(i == 0))
        parts.append(part)
    stack(parts, out)
    render(['task_outcome'], out.replace('.png', '-outcome.png'), '⑤ 작업 결과 처리 (예전 Replan 을 조건 + Fallback 으로 나눔)', legend=True)
