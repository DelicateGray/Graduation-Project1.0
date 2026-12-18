"""Exact port of rp_core::bounded_search (bounded_search.hpp) on a hand-checkable
H=2 toy, plus a mean-V/UCB legacy run on the same tree for comparison.

Rewards (all feasible stage rewards nonpositive, gamma = 0.7):
  root : CK -10, CL -13, CR -20
  CK   : CK  -9, CL  -1, AR -8000 (collision -> failed)
  CL   : CK  -1, CL  -2, AR  -3
  CR   : CK  -1, CL  -2, CR  -3
Optimal: CK -> CL = -10 + 0.7 * -1 = -10.7
"""
import math
import random

MISSING = -math.inf
GAMMA = 0.7
H = 2
ACTIONS = [1, 4, 6]
NAME = {1: "CK", 4: "CL", 6: "AR", 0: "AR"}
TABLE = {
    (0, 1): -10.0, (0, 4): -13.0, (0, 6): -20.0,
    (1, 1): -9.0,  (1, 4): -1.0,  (1, 6): -8000.0,
    (4, 1): -1.0,  (4, 4): -2.0,  (4, 6): -3.0,
    (6, 1): -1.0,  (6, 4): -2.0,  (6, 6): -3.0,
}


def edge(node_act, a, depth):
    """Return (reward, failed, next_action). node_act=-1 for the root."""
    failed = (node_act == 1 and a == 6)  # CK -> AR collides at depth 2
    reward = TABLE[(0 if node_act < 0 else node_act, a)]
    return reward, failed, a


class Node:
    def __init__(self, parent, action, depth, prefix):
        self.parent = parent
        self.action = action
        self.depth = depth
        self.prefix = prefix
        self.upper = prefix
        self.lower = MISSING
        self.best_leaf = -1
        self.visits = 0
        self.child = {}


def run_bounded(budget, verbose=True):
    tree = [Node(-1, -1, 0, 0.0)]
    frozen = 0
    numeric_error = False
    discount = [1.0] * H
    for d in range(1, H):
        discount[d] = discount[d - 1] * GAMMA
    root_failures = {a: 0 for a in ACTIONS}
    worst_failed = {a: math.inf for a in ACTIONS}
    limit = budget if budget > 0 else len(ACTIONS)
    iterations = 0

    def expand(parent, action):
        nonlocal frozen, numeric_error
        act = tree[parent].action
        reward, failed, next_act = edge(act, action, tree[parent].depth + 1)
        depth = tree[parent].depth + 1
        prefix = tree[parent].prefix + discount[depth - 1] * reward
        if not math.isfinite(prefix) or (not failed and reward > 0.0):
            numeric_error = True
            return -1
        n = Node(parent, next_act, depth, prefix)
        if failed:
            n.upper = MISSING
            frozen += 1
        elif depth == H:
            n.lower = prefix
            n.best_leaf = len(tree)
        tree.append(n)
        tree[parent].child[action] = len(tree) - 1
        return len(tree) - 1

    def refresh(idx):
        n = tree[idx]
        n.upper = MISSING
        n.lower = MISSING
        n.best_leaf = -1
        for a in ACTIONS:
            c = n.child.get(a, -1)
            if c < 0:
                n.upper = max(n.upper, n.prefix)
            else:
                n.upper = max(n.upper, tree[c].upper)
                if tree[c].lower > n.lower:
                    n.lower = tree[c].lower
                    n.best_leaf = tree[c].best_leaf

    while iterations < limit:
        idx = 0
        action = -1
        if iterations < len(ACTIONS):
            action = ACTIONS[iterations]
            how = "cover"
        else:
            if tree[0].upper <= tree[0].lower:
                break
            how = "explore"
            while True:
                n = tree[idx]
                best_upper = MISSING
                fewest = 1 << 30
                action = -1
                for a in ACTIONS:
                    c = n.child.get(a, -1)
                    up = n.prefix if c < 0 else tree[c].upper
                    if up <= tree[0].lower or (c >= 0 and up <= tree[c].lower):
                        continue
                    visits = 0 if c < 0 else tree[c].visits
                    if up > best_upper or (up == best_upper and visits < fewest):
                        best_upper = up
                        fewest = visits
                        action = a
                if action < 0 or n.child.get(action, -1) < 0:
                    break
                idx = n.child[action]
        if action < 0:
            break
        discovery = tree[idx].depth + 1
        idx = expand(idx, action)
        while idx >= 0 and tree[idx].upper != MISSING and tree[idx].depth < H:
            idx = expand(idx, action)
        if idx < 0:
            break
        tree[idx].visits += 1
        first = tree[idx].action
        p = tree[idx].parent
        while p >= 0:
            if tree[p].depth == 1:
                first = tree[p].action
            tree[p].visits += 1
            refresh(p)
            p = tree[p].parent
        if tree[idx].upper == MISSING:
            root_failures[first] += 1
            worst_failed[first] = min(worst_failed[first], tree[idx].prefix)
        iterations += 1
        if verbose:
            def fmt(v):
                return "-inf" if v == MISSING else f"{v:.3f}"
            kids = " ".join(
                f"{NAME[a]}[{fmt(tree[tree[0].child[a]].lower)},"
                f"{fmt(tree[tree[0].child[a]].upper)}]"
                for a in ACTIONS if a in tree[0].child
            )
            leaf = tree[idx]
            flag = " FAIL" if leaf.upper == MISSING else ""
            print(f"it{iterations - 1} {how:7s} a={NAME[action]:2s} "
                  f"d={leaf.depth} prefix={leaf.prefix:9.3f}{flag}  "
                  f"root[{fmt(tree[0].lower)},{fmt(tree[0].upper)}]  {kids}")

    result = {
        "actions": [],
        "lower": tree[0].lower,
        "upper": tree[0].upper,
        "infeasible": tree[0].upper == MISSING,
        "frozen": frozen,
        "nodes": len(tree),
        "iterations": iterations,
        "root_upper": {a: (0.0 if a not in tree[0].child else tree[tree[0].child[a]].upper)
                       for a in ACTIONS},
        "root_lower": {a: MISSING if a not in tree[0].child else tree[tree[0].child[a]].lower
                       for a in ACTIONS},
        "root_visits": {a: 0 if a not in tree[0].child else tree[tree[0].child[a]].visits
                        for a in ACTIONS},
        "root_failures": root_failures,
        "worst_failed": worst_failed,
        "numeric_error": numeric_error,
        "sequence_proven": False,
        "first_action_proven": False,
    }
    if tree[0].best_leaf >= 0:
        result["sequence_proven"] = tree[0].upper <= tree[0].lower
        idx = tree[0].best_leaf
        path = []
        while idx > 0:
            path.append(tree[idx].action)
            idx = tree[idx].parent
        result["actions"] = list(reversed(path))
        result["first_action_proven"] = all(
            a == result["actions"][0] or result["root_upper"][a] <= result["lower"]
            for a in ACTIONS
        )
    return result


# ---------------------------------------------------------------- legacy mean
def run_legacy(seed, iterations=150):
    rng = random.Random(seed)
    tree = [{"par": -1, "dep": 0, "act": -1, "R": 0.0, "N": 0, "V": 0.0,
             "ch": {a: -1 for a in ACTIONS}, "term": False}]
    for _ in range(iterations):
        node, path = 0, [0]
        while not tree[node]["term"] and tree[node]["dep"] < H:
            unexp = [a for a in ACTIONS if tree[node]["ch"][a] < 0]
            if unexp:
                a = rng.choice(unexp)
                r, failed, next_act = edge(tree[node]["act"], a, tree[node]["dep"] + 1)
                tree.append({"par": node, "dep": tree[node]["dep"] + 1, "act": next_act,
                             "R": r, "N": 0, "V": 0.0,
                             "ch": {x: -1 for x in ACTIONS}, "term": failed})
                tree[node]["ch"][a] = len(tree) - 1
                node = len(tree) - 1
                path.append(node)
                break
            best_ucb, best_kid = -1e300, -1
            logN = math.log(max(tree[node]["N"], 1))
            for a in ACTIONS:
                kid = tree[node]["ch"][a]
                ucb = tree[kid]["V"] + 2.0 * math.sqrt(logN / max(tree[kid]["N"], 1))
                if ucb > best_ucb:
                    best_ucb, best_kid = ucb, kid
            node = best_kid
            path.append(node)
        if not tree[node]["term"] and tree[node]["dep"] < H:
            act = tree[node]["act"]
            total, disc, st = 0.0, 1.0, act
            for d in range(tree[node]["dep"] + 1, H + 1):
                r, failed, _ = edge(st, act, d)
                total += disc * r
                if failed:
                    break
                st = act
                disc *= GAMMA
            G = total
        else:
            G = 0.0
        for p in reversed(path[1:]):
            G = tree[p]["R"] + GAMMA * G
            tree[p]["N"] += 1
            tree[p]["V"] += (G - tree[p]["V"]) / tree[p]["N"]
        tree[0]["N"] += 1

    node, chosen = 0, None
    for _ in range(H):
        kids = [tree[node]["ch"][a] for a in ACTIONS
                if tree[node]["ch"][a] >= 0 and tree[tree[node]["ch"][a]]["N"] > 0]
        if not kids:
            break
        vmax = max(tree[k]["V"] for k in kids)
        best = max((k for k in kids if tree[k]["V"] >= vmax - 1e-9),
                   key=lambda k: tree[k]["N"])
        if chosen is None:
            chosen = tree[best]["act"]
        node = best
    root_mean = {NAME[a]: (round(tree[tree[0]["ch"][a]]["V"], 3)
                           if tree[0]["ch"][a] >= 0 else None) for a in ACTIONS}
    visits = {NAME[a]: (tree[tree[0]["ch"][a]]["N"]
                        if tree[0]["ch"][a] >= 0 else 0) for a in ACTIONS}
    return chosen, root_mean, visits, tree


if __name__ == "__main__":
    print("=== bounded search (budget 10) ===")
    r = run_bounded(10)
    print("\nfinal:", {k: r[k] for k in
                       ("actions", "lower", "upper", "frozen", "nodes", "iterations",
                        "sequence_proven", "first_action_proven", "root_failures",
                        "worst_failed")})
    print("root_upper:", r["root_upper"])
    print("root_lower:", r["root_lower"])
    print("root_visits:", r["root_visits"])

    print("\n=== budget sweep ===")
    for b in (0, 3, 4, 5, 10):
        rr = run_bounded(b, verbose=False)
        print(f"budget={b:2d} actions={[NAME[a] for a in rr['actions']]} "
              f"L={rr['lower']:.3f} U={rr['upper']:.3f} "
              f"proven={rr['sequence_proven']} frozen={rr['frozen']}")

    print("\n=== legacy mean/UCB on the same tree, 40 seeds ===")
    choices = {}
    for seed in range(1, 41):
        chosen, _, _, _ = run_legacy(seed)
        choices[NAME[chosen]] = choices.get(NAME[chosen], 0) + 1
    print("first-action counts:", choices)
    chosen, root_mean, visits, tree = run_legacy(1)
    print("seed 1 chosen:", NAME[chosen], " root mean:", root_mean, " visits:", visits)
    ck = tree[tree[0]["ch"][1]]
    kids = ", ".join(f"{NAME[a]}:N={tree[ck['ch'][a]]['N']},V={tree[ck['ch'][a]]['V']:.3f}"
                     for a in ACTIONS if ck["ch"][a] >= 0)
    print(f"seed 1 CK: N={ck['N']} mean={ck['V']:.3f}  children: {kids}")
    cl = tree[tree[0]["ch"][4]]
    print(f"seed 1 CL: N={cl['N']} mean={cl['V']:.3f}")
