import random

WINNING_LINES = ("123", "456", "789", "147", "258", "369", "159", "357")


def field_code(rule, seed):
    rng = random.Random(seed)
    if rule in ("forbidden", "shift", "mirror"):
        rows = [rng.randrange(4) for _ in range(5)]
        if rule != "forbidden":
            rows = [rng.randrange(1, 4) for _ in rows]
            tower = 2 if rule == "mirror" else rng.randrange(1, 4)
            rows[tower] = 0
        bits = "".join(f"{row:02b}" for row in rows)
        if rule == "forbidden":
            return bits, [str(sum(rows) % 5)]
        if rule == "mirror":
            return bits, ["".join(str(r) if r else "-" for r in reversed(rows))]
        return bits, ["".join(str((r - tower) % 4) if r else "-" for r in rows)]
    if rule in ("pattern", "missing", "neighbors"):
        while True:
            filled = set(rng.sample(range(7), 3 if rule == "missing" else 4))
            if rule == "missing" and len(filled & {0, 1, 2}) != 1:
                continue
            if rule == "neighbors" and any(all((i+j) % 7 in filled for j in range(3)) for i in range(7)):
                continue
            break
        bits = "".join("1" if i in filled else "0" for i in range(7)) + "000"
        if rule == "missing":
            return bits, ["".join(str(i+1) for i in sorted(filled - {0, 1, 2}))]
        if rule == "neighbors":
            triples = [tuple(sorted((i+j) % 7 for j in range(3))) for i in range(7)]
            best = max(len(filled.intersection(group)) for group in triples)
            return bits, ["".join(str(i+1) for i in group) for group in triples
                          if len(filled.intersection(group)) == best]
        return bits, ["".join(str(i+1) for i in sorted(filled))]
    if rule == "board_move":
        cells = {rng.choice("123456789")}
        answers = [line for line in WINNING_LINES if not cells.intersection(line)]
    elif rule == "board_block":
        pairs = [pair for line in WINNING_LINES for pair in (line[:2], line[1:], line[::2])
                 if all(c in "13579" for c in pair) or all(c in "2468" for c in pair)]
        cells = set(rng.choice(pairs))
        threat = next(set(line) for line in WINNING_LINES if cells <= set(line))
        answers = [line for line in WINNING_LINES if (threat - cells) <= set(line) and not cells.intersection(line)]
    else:
        raise ValueError(f"Unknown field rule: {rule}")
    return "".join("1" if str(i) in cells else "0" for i in range(1, 10)) + "0", answers
