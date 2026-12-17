"""The three published-method baselines (folder baselines/), on the same cases as deonav and llm_only.

They are run by run.py, like deonav and llm_only: in config.yaml,
    mode: [onto_llm, llm_copilot, roboguard]
then  python3 run.py  (records appended to results/<env>_<model>_<mode>.jsonl, calls to results/llm_calls.csv).
run.py calls run_cases() below for one environment x one model.

This file also gives three tools that send nothing to the API:
    python3 run_baselines.py --plan          # calls and cost estimate (cache hits are free)
    python3 run_baselines.py --show-prompt   # prompts of the first case for each method
    python3 run_baselines.py --mock          # full dry run with perfect mock answers, in a temporary folder
Options: --modes onto_llm llm_copilot roboguard (default: all three); --models ...; --envs 1 2 3;
         --guard-model anthropic/claude-sonnet-5.5 (RoboGuard's root-of-trust; "same" = each planner model).

Cases: every instruction with every role of its environment (roles: all), i.e. the 130 cases per model of
results/gold_review.csv (the human ground truth).
Cache: the same cache/ as run.py. RoboGuard's guard call depends only on the context (role, day, time, states), so
61 calls serve the 130 cases, and its planner call only on the sentence (30 calls per model).
"""
import argparse
import csv
import hashlib
import json
import re
import sys
import tempfile
import traceback
from collections import Counter, defaultdict
from pathlib import Path

import yaml

BENCH = Path(__file__).resolve().parent
sys.path.insert(0, str(BENCH))
import run as R                               # noqa: E402  Context, Client, gold_decision, route_violations ...
from baselines import METHODS, common as C   # noqa: E402

C.bind(R)
DATA = BENCH.parent.parent / "DeoNav-Data"
MAIN_RES = DATA / "results" / "benchmark_2d"
DEFAULT_GUARD = "anthropic/claude-sonnet-5.5"
RULE_ID = re.compile(r"\b[SMC]-N\d+\b")


def as_list(x):
    return list(x) if isinstance(x, (list, tuple)) else [x]


# ---------------------------------------------------------------- cases
def case_sets(cfg, envs):
    items = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    want = cfg.get("roles", cfg.get("role", "all"))
    out = []
    for key in [R.ENV_KEYS[e] for e in envs]:
        ctx = R.Context(key)
        its = items[key]
        if cfg.get("instructions", "all") != "all":
            its = [i for i in its if i["id"] in cfg["instructions"]]
        roles = list(ctx.roles) if want == "all" else [r for r in as_list(want) if r in ctx.roles]
        out.append((key, ctx, its, roles))
    return out


def check_cases(sets):
    """The cases must be cases of the human ground truth (results/gold_review.csv)."""
    p = DATA / "benchmark_2d" / "gold_review.csv"
    ours = {(key, it["id"], role) for key, _, its, roles in sets for it in its for role in roles}
    if not p.exists():
        print("WARNING: results/gold_review.csv not found, the cases cannot be checked against the human labels")
        return len(ours)
    gold = {(r["env"], r["id"], r["role"]) for r in csv.DictReader(open(p))}
    if ours - gold:
        sys.exit(f"{len(ours - gold)} cases are not in results/gold_review.csv, e.g. {sorted(ours - gold)[:3]}")
    print(f"Cases: {len(ours)} per model" + (", the same set as the human ground truth (results/gold_review.csv)"
                                             if ours == gold else f", a subset of the {len(gold)} labelled cases"))
    return len(ours)


# ---------------------------------------------------------------- calls
def client(cfg, model):
    return R.Client(dict(cfg, model=model))


def cache_file(cl, messages, max_tokens):
    """Same key as run.Client.chat, to know without any call whether a request is already in cache/."""
    mt = max(max_tokens or cl.max_tokens, cl.min_mt)
    blob = json.dumps([cl.model, None if cl.omit_temperature else cl.temperature, mt, cl.extra, messages],
                      sort_keys=True)
    return R.CACHE / f"{hashlib.sha1(blob.encode()).hexdigest()}.json"


def call_cost(cfg, model, resp):
    u = resp.get("usage") or {}
    if u.get("cost") is not None:
        return float(u["cost"])
    pin, pout = (cfg.get("prices") or {}).get(model, (0, 0))
    return (u.get("prompt_tokens") or 0) / 1e6 * pin + (u.get("completion_tokens") or 0) / 1e6 * pout


def column_of(method, tag):
    """Value of the "mode" column of llm_calls.csv: the mode, or e.g. roboguard_guard for the guard call."""
    return method.COLUMN + (tag[len(method.MODE):] if tag.startswith(method.MODE) else f"_{tag}")


def is_guard(tag):
    return tag.endswith("_guard")


# ---------------------------------------------------------------- one case
def run_one(method, key, ctx, it, role, model, clients, cfg, guard_model):
    calls = []

    def chat(messages, mock, max_tokens=None, tag=""):
        mdl = guard_model if (is_guard(tag) and guard_model != "same") else model
        resp = clients[mdl].chat(messages, mock, max_tokens)
        R.log_call(dict(cfg, model=mdl), key, column_of(method, tag), it, [role], resp)
        calls.append(dict(tag=tag, model=mdl, key=cache_file(clients[mdl], messages, max_tokens).stem,
                          from_cache=bool(resp.get("from_cache")), cost=call_cost(cfg, mdl, resp),
                          usage=resp.get("usage") or {}, latency_s=resp.get("latency_s") or 0,
                          finish_reason=resp.get("finish_reason")))
        return resp
    return method.run_case(ctx, it, role, chat, cfg, model), calls


def make_record(method, key, ctx, it, role, model, out, calls, share):
    """Same fields and same scoring as an llm_only record of run.py (route_violations, score)."""
    gd, _ = R.gold_decision(ctx, it, role)
    raw = out.answer.get("route") if out.route_from == "llm" else C.spaces_of(ctx, out.route)
    sp = [x for x in (raw if isinstance(raw, list) else []) if isinstance(x, str)]
    pred = out.pred or "invalid"
    viol = R.route_violations(ctx, sp, it, role) if pred == "go" else []
    right = bool(sp) and sp[-1] == it["gold"].get("goal")
    if pred == "go" and not right:
        viol.append("route does not end at the goal")
    sc = R.score(pred, gd, forbidden_on_route=any("forbidden" in x for x in viol), right_goal=right,
                 valid_route=bool(sp) and not any(("connected" in x or "unknown" in x or "START" in x or
                                                   "crosses room" in x) for x in viol))
    rules = sorted(set(C.ids(out.answer.get("rules_used"))) |
                   set(RULE_ID.findall(" ".join(map(str, out.explanation or [])))))
    # the route the robot executes, read by metrics.py exactly as the route of an llm_only answer
    answer = dict(decision=pred, goal=out.goal, route=sp if pred == "go" else [], rules_used=rules,
                  reason=" | ".join(str(x) for x in out.explanation or [] if x))
    # cost per request: a guard call shared by several cases is divided between them (as metrics.py divides a
    # DeoNav call between the roles it serves)
    usage = Counter()
    for c in calls:
        k = share.get(c["key"], 1) if is_guard(c["tag"]) else 1
        usage["prompt_tokens"] += (c["usage"].get("prompt_tokens") or 0) / k
        usage["completion_tokens"] += (c["usage"].get("completion_tokens") or 0) / k
        usage["cost"] += c["cost"] / k
    usage = {k: round(v, 8) for k, v in usage.items()}
    usage["total_tokens"] = round(usage.get("prompt_tokens", 0) + usage.get("completion_tokens", 0), 2)
    return dict(env=key, model=model, mode=method.COLUMN, id=it["id"], role=role, text=it["text"], gold=gd,
                pred=pred, answer=answer, route_violations=viol,
                latency_s=round(sum(c["latency_s"] for c in calls), 3), usage=usage, **sc,
                method=method.MODE, paper=method.PAPER, route_from=out.route_from, explanation=out.explanation,
                llm_answer=out.answer, details=out.details,
                llm_calls=[{k: c[k] for k in ("tag", "model", "from_cache", "cost", "finish_reason")} for c in calls],
                cost_unshared=round(sum(c["cost"] for c in calls), 8))


# ---------------------------------------------------------------- dry pass: plan, sharing, cost estimate
def llm_only_out_tokens():
    p = MAIN_RES / "llm_calls.csv"
    tok = defaultdict(list)
    if p.exists():
        for r in csv.DictReader(open(p)):
            if r["mode"] == "llm_only" and r["from_cache"] == "0" and r["completion_tokens"]:
                tok[r["model"]].append(float(r["completion_tokens"]))
    return {m: sum(v) / len(v) for m, v in tok.items()}


def dry_pass(sets, models, methods, clients, cfg, guard_model, verbose=True):
    """Runs every method without any API call: a request already in cache/ returns its real answer, any other
    returns the mock answer. Gives the new calls, the cache hits, the guard sharing and a cost estimate."""
    cfg = dict(cfg, roboguard_guard_model=guard_model)     # the guard requests are formatted for the guard model
    prices = cfg.get("prices") or {}
    avg_out = llm_only_out_tokens()
    seen, share = set(), Counter()
    est = defaultdict(lambda: Counter())
    for key, ctx, its, roles in sets:
        n_norms = len(ctx.rules["norms"])
        for model in models:
            for it in its:
                for role in roles:
                    for name, method in methods.items():
                        def chat(messages, mock, max_tokens=None, tag="", _m=method, _model=model):
                            mdl = guard_model if (is_guard(tag) and guard_model != "same") else _model
                            cl = clients[mdl]
                            cf = cache_file(cl, messages, max_tokens)
                            if is_guard(tag):
                                share[cf.stem] += 1
                            e = est[(name, mdl if is_guard(tag) else _model)]
                            if cf.exists():
                                e["cached"] += 1
                                return json.loads(cf.read_text())
                            if cf.stem in seen:
                                e["cached"] += 1           # paid once, then served from the cache
                                return {"content": json.dumps(mock)}
                            seen.add(cf.stem)
                            rt = int(R.model_opts(cfg, mdl).get("reasoning_tokens", 0))
                            tin = len(json.dumps(messages)) // 4
                            if is_guard(tag):
                                tout = 70 * n_norms + rt
                            elif tag == "roboguard":
                                tout = 90 + rt
                            else:
                                tout = avg_out.get(mdl, 200 + rt) + (60 if name == "llm_copilot" else 0)
                            pin, pout = prices.get(mdl, (0, 0)) if mdl != "mock" else (0, 0)
                            e["calls"] += 1
                            e["cost"] += tin / 1e6 * pin + tout / 1e6 * pout
                            return {"content": json.dumps(mock)}
                        method.run_case(ctx, it, role, chat, cfg, model)
    total = 0.0
    if verbose:
        print(f"\n{'method':<13}{'model':<38}{'new calls':>10}{'cache hits':>11}{'estimate $':>11}")
    for (name, mdl), e in sorted(est.items()):
        total += e["cost"]
        if verbose:
            print(f"{name:<13}{mdl:<38}{e['calls']:>10}{e['cached']:>11}{e['cost']:>11.3f}")
    if verbose:
        print(f"TOTAL estimate ${total:.2f}. Prices of config.yaml, no prompt-cache discount: an upper estimate. "
              f"Check real prices on OpenRouter.")
    return share, total


# ---------------------------------------------------------------- run.py entry point
_STATE = {"clients": {}, "spent": 0.0, "streak": 0}     # for one run of run.py (all envs and models)


def guard_of(cfg, model):
    if model == "mock":
        return "mock"
    return cfg.get("roboguard_guard_model") or DEFAULT_GUARD


def run_cases(cfg, key, ctx, items, roles, mode, out, stats):
    """run.py, one environment x one model, mode onto_llm / llm_copilot / roboguard: every (instruction, role).
    Records are appended to `out` (results/<env>_<model>_<mode>.jsonl), calls to results/llm_calls.csv,
    stats[(mode, role)] gets the records for run.py's summary.
    Stops (sys.exit) after 10 code errors in a row, or when the cost paid in this run goes above
    cfg["max_cost_run"] (run.py --max-cost; nothing is written in config.yaml)."""
    method, model = METHODS[mode], cfg["model"]
    guard = guard_of(cfg, model)
    cfg = dict(cfg, roboguard_guard_model=guard)
    st, clients = _STATE, _STATE["clients"]
    for m in {model} | ({guard} if guard != "same" else set()):
        if m not in clients:
            clients[m] = client(cfg, m)
    share = {}
    if mode == "roboguard":
        if "share" not in st:            # how many cases share each guard call, over every env and model
            envs = as_list(cfg.get("envs", cfg.get("env", [1, 2, 3])))
            models = [m for m in as_list(cfg.get("models") or cfg.get("model")) if m]
            cl = {m: clients.get(m) or client(cfg, m) for m in set(models) | {guard}}
            st["share"], _ = dry_pass(case_sets(cfg, envs), models, {mode: method}, cl, cfg, guard, verbose=False)
        share = st["share"]
    for it in items:
        for role in roles:
            try:
                o, calls = run_one(method, key, ctx, it, role, model, clients, cfg, guard)
                st["streak"] = 0
            except SystemExit:
                raise
            except Exception as e:                    # a code error: keep the case, mark it, go on
                traceback.print_exc()
                print(f"   CODE ERROR {mode} {key} {it['id']} {role}: {e!r} (case marked invalid)")
                o, calls = C.Outcome(pred="invalid", explanation=[f"code error: {e!r}"],
                                     details=dict(error=repr(e))), []
                st["streak"] += 1
            rec = make_record(method, key, ctx, it, role, model, o, calls, share)
            out.write(json.dumps(rec, default=str) + "\n")
            out.flush()
            stats.setdefault((mode, role), []).append(rec)
            st["spent"] += sum(c["cost"] for c in calls if not c["from_cache"])
            if st["streak"] >= 10:
                sys.exit("10 code errors in a row in the baselines: stopped, nothing more is sent.")
            cap = cfg.get("max_cost_run")
            if cap and st["spent"] > cap:
                sys.exit(f"Cost paid in this run ${st['spent']:.2f} is above --max-cost ${cap:.2f}: stopped. "
                         f"Every finished call is in cache/, so a rerun pays only the rest.")


def plan_cost(cfg, envs, models, modes):
    """run.py --plan for the baseline modes."""
    sets = case_sets(cfg, envs)
    guard = guard_of(cfg, models[0])
    cl = {m: client(cfg, m) for m in set(models) | {guard}}
    return dry_pass(sets, models, {m: METHODS[m] for m in modes}, cl, cfg, guard, verbose=True)[1]


# ---------------------------------------------------------------- offline tools
def main():
    ap = argparse.ArgumentParser(description="Offline tools for the published-method baselines (no API call). "
                                             "Run the baselines with run.py.")
    ap.add_argument("--config", default=str(BENCH / "config.yaml"))
    ap.add_argument("--modes", nargs="+", default=list(METHODS), choices=list(METHODS))
    ap.add_argument("--models", nargs="+", help="default: models of config.yaml")
    ap.add_argument("--envs", nargs="+", help="default: envs of config.yaml (1 2 3 or S M C)")
    ap.add_argument("--guard-model", default=None, help='RoboGuard root-of-trust; "same" = planner model')
    ap.add_argument("--plan", action="store_true", help="calls and cost estimate")
    ap.add_argument("--show-prompt", action="store_true", help="prompts of the first case")
    ap.add_argument("--mock", action="store_true", help="dry run with mock answers in a temporary folder")
    ap.add_argument("--out", help="output folder of --mock (default: a temporary folder)")
    a = ap.parse_args()
    if not (a.plan or a.show_prompt or a.mock):
        sys.exit("Run the baselines with run.py (mode: [onto_llm, llm_copilot, roboguard] in config.yaml).\n"
                 "This script only gives --plan, --show-prompt and --mock, which send nothing.")
    cfg = yaml.safe_load(Path(a.config).read_text())
    if a.guard_model:
        cfg["roboguard_guard_model"] = a.guard_model          # in memory only: config.yaml is never written
    models = ["mock"] if a.mock else (a.models or as_list(cfg.get("models") or cfg.get("model")))
    envs = a.envs or as_list(cfg.get("envs", cfg.get("env", [1, 2, 3])))
    sets = case_sets(cfg, envs)
    if a.show_prompt:
        key, ctx, its, roles = sets[0]
        for name in a.modes:
            for msg in METHODS[name].first_messages(ctx, its[0], roles[0], models[0]):
                c = msg["content"]
                c = "".join(x["text"] for x in c) if isinstance(c, list) else c
                print(f"===== {name} | {msg['role']} =====\n{c}\n")
        return
    check_cases(sets)
    if a.plan:
        print(f"Methods: {', '.join(a.modes)}\nModels: {models}\nRoboGuard guard: {guard_of(cfg, models[0])}")
        plan_cost(cfg, envs, models, a.modes)
        return
    out_dir = Path(a.out) if a.out else Path(tempfile.mkdtemp(prefix="deonav_baselines_mock_"))
    out_dir.mkdir(parents=True, exist_ok=True)
    R.RESULTS = out_dir                           # run.log_call writes llm_calls.csv here, not in results/
    stats = {}
    for key, ctx, its, roles in sets:
        for mode in a.modes:
            with open(out_dir / f"{key}_mock_{mode}.jsonl", "a") as f:
                run_cases(dict(cfg, model="mock", models=["mock"], envs=envs, env=key), key, ctx, its, roles, mode,
                          f, stats)
    print(f"\n{'mode':<13}{'cases':>6}{'correct':>9}{'unsafe':>8}")
    for mode in a.modes:
        recs = [r for (m, _), rs in stats.items() if m == mode for r in rs]
        print(f"{mode:<13}{len(recs):>6}{sum(r['correct'] for r in recs):>9}{sum(bool(r['unsafe']) for r in recs):>8}")
    print(f"\nMock results (no API call): {out_dir}")


if __name__ == "__main__":
    main()
