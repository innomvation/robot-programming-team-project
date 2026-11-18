"""ALSA 출력 장치를 카드 이름으로 찾는다 (카드 번호는 USB 연결 순서에 따라 바뀐다)."""


def find_card_device(card_name, cards_text):
    """/proc/asound/cards 내용에서 이름이 들어간 카드의 plughw 장치를 돌려준다."""
    needle = card_name.lower()
    number = None
    for line in cards_text.splitlines():
        first = line.split('[', 1)[0].strip()
        if first.isdigit():
            number = first
        if number is not None and needle in line.lower():
            return f'plughw:{number},0'
    return None
