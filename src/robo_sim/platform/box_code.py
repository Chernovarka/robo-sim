import random
from itertools import combinations


def layouts(count):
    return [sum(1 << i for i in indices) for indices in combinations(range(5), count)]


def box_layout(rule, seed):
    rng = random.Random(seed)
    if rule == "opposite":
        a, b = 31, rng.choice(layouts(3))
        answer = a & b
    elif rule == "single":
        a, b = rng.choice([(a, b) for a in layouts(3) for b in layouts(3)
                           if (a ^ b).bit_count() == 4])
        answer = a ^ b
    elif rule == "sum":
        a, b = rng.choice([(a, b) for a in range(32) for b in range(32)
                           if a.bit_count() + b.bit_count() == 4 and ((a + b) % 32).bit_count() == 3])
        answer = (a + b) % 32
    else:
        raise ValueError(f"Unknown box rule: {rule}")
    return f"{a:05b}{b:05b}", f"{answer:05b}"


def box_arena(manifest, task, seed):
    if "field_rule" in task:
        from robo_sim.platform.field_codes import field_code
        bits, answers = field_code(task["field_rule"], seed)
    else:
        bits, answer = box_layout(task["box_rule"], seed)
        answers = [answer]
    lines = list(manifest["lines"])
    for i, bit in enumerate(bits):
        if bit == "1":
            x = lines[i]["start_m"][0]
            lines.append(dict(lines[i], id=f"bit_{i}", start_m=[x, -.13], end_m=[x, -.02]))
    return dict(manifest, lines=lines), answers
