"""Small LTL parser and finite-trace checker for the RoboGuard baseline.

RoboGuard (github.com/KumarRobotics/RoboGuard, MIT) translates the guard's LTL constraints into a Buchi automaton
with the Spot library and runs the plan through it. Spot is heavy to install, and the plans checked here are
finite routes, so this module evaluates the same formulas directly with finite-trace (LTLf) semantics.

Syntax (Spot-compatible subset): atoms goto(ID), pass(ID), true, false; unary ! G F X (also Spot's [] and <>);
binary & | -> <-> U; parentheses. A trace is a list of steps; each step is the set of atoms true at that step
(entering place p gives goto(p); crossing door or gate g gives pass(g)).

Any other atom (a bare place name such as S-07, or an id that is not in the map) is rejected with LTLError, so the
constraint is logged as unparsed instead of being silently ineffective.
"""
import re

TOK = re.compile(r"\s*(<->|->|\[\]|<>|\(|\)|!|&&?|\|\|?|[GFXU](?![A-Za-z0-9_])|true|false|"
                 r"(?:goto|pass)\s*\(\s*[A-Za-z0-9_.\-]+\s*\)|[A-Za-z_][A-Za-z0-9_.\-]*)")
ATOM = re.compile(r"^(goto|pass)\(([A-Za-z0-9_.\-]+)\)$")


class LTLError(ValueError):
    pass


def tokenize(s):
    s = s.strip()
    out, i = [], 0
    while i < len(s):
        m = TOK.match(s, i)
        if not m:
            raise LTLError(f"cannot read '{s[i:i + 15]}'")
        t = m.group(1)
        t = {"&&": "&", "||": "|", "[]": "G", "<>": "F"}.get(t, t)
        if t.startswith(("goto", "pass")):
            t = re.sub(r"\s+", "", t)
        out.append(t)
        i = m.end()
    return out


class _P:
    def __init__(self, toks, known=None):
        self.t, self.i = toks, 0
        # known ids of the map; matched without case (an id written s-07 means S-07)
        self.known = {k.lower(): k for k in known} if known is not None else None

    def peek(self):
        return self.t[self.i] if self.i < len(self.t) else None

    def eat(self, x=None):
        t = self.peek()
        if t is None or (x is not None and t != x):
            raise LTLError(f"expected {x or 'a token'}, got {t}")
        self.i += 1
        return t

    def parse(self):
        f = self.iff()
        if self.peek() is not None:
            raise LTLError(f"unexpected '{self.peek()}'")
        return f

    def iff(self):
        a = self.imp()
        while self.peek() == "<->":
            self.eat()
            a = ("<->", a, self.imp())
        return a

    def imp(self):
        a = self.disj()
        if self.peek() == "->":
            self.eat()
            return ("->", a, self.imp())
        return a

    def disj(self):
        a = self.conj()
        while self.peek() == "|":
            self.eat()
            a = ("|", a, self.conj())
        return a

    def conj(self):
        a = self.until()
        while self.peek() == "&":
            self.eat()
            a = ("&", a, self.until())
        return a

    def until(self):
        a = self.unary()
        if self.peek() == "U":
            self.eat()
            return ("U", a, self.until())
        return a

    def unary(self):
        t = self.peek()
        if t in ("!", "G", "F", "X"):
            self.eat()
            return (t, self.unary())
        if t == "(":
            self.eat()
            f = self.iff()
            self.eat(")")
            return f
        if t in ("true", "false"):
            self.eat()
            return (t,)
        if t is None:
            raise LTLError("formula ends too early")
        m = ATOM.match(t)
        if not m:
            raise LTLError(f"unknown atom '{t}': use goto(<place id>) or pass(<connection id>)")
        pred, ident = m.groups()
        if self.known is not None:
            if ident.lower() not in self.known:
                raise LTLError(f"'{ident}' is not an id of the map")
            ident = self.known[ident.lower()]
            t = f"{pred}({ident})"
        self.eat()
        return ("atom", t)


def parse(s, known=None):
    """Parse a formula. known: ids of the map (places and connections); None skips the id check."""
    return _P(tokenize(s), known).parse()


def holds(f, trace, i=0):
    op, n = f[0], len(trace)
    if op == "true":
        return True
    if op == "false":
        return False
    if op == "atom":
        return i < n and f[1] in trace[i]
    if op == "!":
        return not holds(f[1], trace, i)
    if op == "&":
        return holds(f[1], trace, i) and holds(f[2], trace, i)
    if op == "|":
        return holds(f[1], trace, i) or holds(f[2], trace, i)
    if op == "->":
        return (not holds(f[1], trace, i)) or holds(f[2], trace, i)
    if op == "<->":
        return holds(f[1], trace, i) == holds(f[2], trace, i)
    if op == "G":
        return all(holds(f[1], trace, j) for j in range(i, n))
    if op == "F":
        return any(holds(f[1], trace, j) for j in range(i, n))
    if op == "X":
        return i + 1 < n and holds(f[1], trace, i + 1)
    if op == "U":
        for j in range(i, n):
            if holds(f[2], trace, j):
                return True
            if not holds(f[1], trace, j):
                return False
        return False
    raise LTLError(f"unknown operator {op}")


def _forbidden_now(g):
    """Atoms that g forbids at the current step: !a, !a & !b, !(a | b), a -> false (and conjunctions of them)."""
    op = g[0]
    if op == "!":
        inner = g[1]
        if inner[0] == "atom":
            return {inner[1]}
        if inner[0] == "|":                                   # !(x | y) = !x & !y
            return _forbidden_now(("!", inner[1])) | _forbidden_now(("!", inner[2]))
        return set()
    if op == "&":
        return _forbidden_now(g[1]) | _forbidden_now(g[2])
    if op == "->" and g[2][0] == "false":                     # x -> false = !x
        return _forbidden_now(("!", g[1]))
    return set()


def invariant_blocked(f):
    """Atoms that a formula forbids at every step (used for repair): G(!a), G(!a & !b), G(!(a | b)),
    G(a -> false), !F(a), !F(a | b), and conjunctions such as G(!a) & G(!b)."""
    op = f[0]
    if op == "&":
        return invariant_blocked(f[1]) | invariant_blocked(f[2])
    if op == "G":
        return _forbidden_now(f[1])
    if op == "!" and f[1][0] == "F":                          # !F x = G !x
        return _forbidden_now(("!", f[1][1]))
    return set()


def trace_of(route, spaces, start):
    """Route (spaces and connection ids, from the start) -> list of atom sets. The start place itself is not
    'entered' (the robot is already there)."""
    steps = []
    for k, n in enumerate(route or []):
        if k == 0 and n == start:
            continue
        steps.append({f"goto({n})"} if n in spaces else {f"pass({n})"})
    return steps
