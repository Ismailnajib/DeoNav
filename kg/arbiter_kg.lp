% =====================================================================
%  DeoNav deontic arbiter for the knowledge-graph facts (env_X_facts.lp)
%  Query facts added at run time by query.py:
%    role(R). now(Minutes). day(D). obs(StateVar,Value).
%    req_avoid(E).              % request-level prohibitions from the LLM parse
% =====================================================================

% ---------- role hierarchy -------------------------------------------------
is_a(R,R)  :- role(R).
is_a(R,P2) :- is_a(R,P), sub_role(P,P2).

% ---------- request-level norms (authority 1) -------------------------------
norm(req(E)) :- req_avoid(E).
modality(req(E),f) :- req_avoid(E).
level(req(E),1) :- req_avoid(E).
target(req(E),E) :- req_avoid(E).

% ---------- current state (observation, else default) ------------------------
observed(V) :- obs(V,_).
state(V,X) :- obs(V,X).
state(V,X) :- default_state(V,X), not observed(V).

% ---------- applicability ---------------------------------------------------
scoped(N) :- applies_to(N,_).
role_ok(N) :- norm(N), not scoped(N).
role_ok(N) :- applies_to(N,R0), role(R), is_a(R,R0).

day_ok(W) :- win(W,_,_), not has_day(W).
day_ok(W) :- win_day(W,D), day(D).
has_day(W) :- win_day(W,_).
active_win(W) :- win(W,A,B), now(T), A <= T, T < B, day_ok(W).

has_window(N) :- window(N,_).
in_window(N)  :- window(N,W), active_win(W).
excepted(N)   :- except_window(N,W), active_win(W).
time_ok(N) :- norm(N), not has_window(N), not excepted(N).
time_ok(N) :- in_window(N), not excepted(N).

state_fail(N) :- when(N,V,X), not state(V,X).

applicable(N) :- norm(N), role_ok(N), time_ok(N), not state_fail(N).

% ---------- conflicts and superiority -----------------------------------------
% beats(M,N): higher authority wins; an explicit override wins at equal or lower level
beats(M,N) :- applicable(M), applicable(N), level(M,A), level(N,B), A > B.
beats(M,N) :- applicable(M), applicable(N), overrides(M,N), level(M,A), level(N,B), A >= B.

conflict(N,M,E) :- applicable(N), applicable(M), target(N,E), target(M,E),
                   modality(N,f), modality(M,p).
conflict(M,N,E) :- conflict(N,M,E).
% a permission only lifts building prohibitions: it never overrides a requester's wish to avoid a place
defeated(N,E,M) :- conflict(N,M,E), beats(M,N), level(N,LN), LN > 1.
unresolved(N,M,E) :- conflict(N,M,E), modality(N,f), not beats(N,M), not beats(M,N).

% A prohibition holds unless an applicable permission beats it on that element.
% An unresolved conflict keeps the prohibition (cautious default).
forbidden(E,N) :- applicable(N), modality(N,f), target(N,E), not defeated(N,E,_).
forbidden(E)   :- forbidden(E,_).
permitted_by(E,N) :- applicable(N), modality(N,p), target(N,E), not defeated(N,E,_).

% ---------- obligations ------------------------------------------------------
obliged(E,N,A,V) :- applicable(N), modality(N,o), target(N,E), action(N,A,V).
evacuate(N) :- applicable(N), modality(N,o), action(N,evacuate,_).

#show forbidden/2.
#show permitted_by/2.
#show defeated/3.
#show unresolved/3.
#show obliged/4.
#show evacuate/1.
