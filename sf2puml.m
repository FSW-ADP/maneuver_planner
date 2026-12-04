function sf2puml(modelFile, outFile, chartName)
% SF2PUML  Exportiert ein Stateflow-Chart als PlantUML-Zustandsdiagramm,
% das StateSmith (ss.cli) direkt in C++ übersetzen kann.
%
% Aufruf:
%   sf2puml('modell.slx', 'out.puml')                  % Modell mit genau einem Chart
%   sf2puml('modell.slx', 'out.puml', 'NameDesCharts') % bestimmtes Chart
%
% Danach Code erzeugen (Klasse und Dateien heißen wie die .puml: out.cpp/out.hpp):
%   ss.cli run --no-ask -b out.puml
%
% Abbildung Stateflow -> StateSmith:
%   - en/entry, du/during, ex/exit -> enter / {...}, do / {...}, exit / {...}
%     Zeilen ohne Schlüsselwort gelten in Stateflow als "en, du:" und landen
%     daher in enter UND do.
%   - Transitionen ohne Event werden do-Transitionen; die Stateflow-Ausführungs-
%     reihenfolge steht als "N." davor. During-Aktionen haben keine Nummer und
%     laufen daher nur, wenn keine Transition schaltet (wie in Stateflow).
%   - Chart-Daten -> AutoExpandedVars (im C++-Code: sm.vars.<name>);
%     Initialwerte werden auf der Default-Transition der Wurzel gesetzt.
%   - after/before(N, sec|msec|usec) -> Vergleich mit der Variablen in_time_s
%     (aktuelle Zeit in Sekunden) und dem beim Betreten gemerkten Zeitpunkt.
%   - MATLAB-Syntax: ~= -> !=, ~ -> !, % -> //, fehlende ";" werden ergänzt.
%   - Reine Durchgangs-Junctions (nur ein bedingungsloser Ausgang) werden
%     weggelassen; nur echte Verzweigungen erscheinen als <<choice>>.
%
% Verwendung des erzeugten Codes (ein Aufruf pro Simulink-Schritt):
%   sm.start();                                   // einmalig
%   sm.vars.in_... = ...; sm.vars.in_time_s = t;  // Eingänge setzen
%   sm.dispatch_event(<Name>::EventId::DO);       // Ausgänge in sm.vars.out_...

[~, mdl] = fileparts(modelFile);
[~, smName] = fileparts(outFile);
smName = matlab.lang.makeValidName(smName);
load_system(modelFile);
rt = sfroot;
m  = rt.find('-isa','Simulink.BlockDiagram','Name',mdl);
charts = m.find('-isa','Stateflow.Chart');

if isempty(charts)
    error('Kein Stateflow-Chart in %s gefunden.', mdl);
end
if nargin >= 3
    charts = charts(arrayfun(@(c) strcmp(c.Name, chartName), charts));
    if isempty(charts), error('Chart "%s" nicht gefunden.', chartName); end
end
if numel(charts) > 1
    fprintf('Mehrere Charts gefunden, bitte Namen als 3. Argument angeben:\n');
    for c = charts', fprintf('  %s\n', c.Path); end
    return
end
ch = charts(1);

C.isML = strcmp(ch.ActionLanguage, 'MATLAB');
C.tVar = 'in_time_s';
G = buildGraph(ch, C.isML);
C.timers = findTimers(ch, G);
[vars, C.init] = chartData(ch, C.isML);
if C.timers.Count > 0
    t0 = values(C.timers);
    vars = [vars; {'double', C.tVar}; [repmat({'double'}, numel(t0), 1), t0(:)]];
end

for J = unique(G.src(G.keep & startsWith(G.src, 'J')))'
    if all(~cellfun(@isempty, G.lab(G.keep & strcmp(G.src, J{1}))))
        warning('sf2puml:noElse', ['Junction %s hat keinen bedingungslosen ' ...
                'Ausgang; StateSmith braucht dort einen else-Zweig.'], J{1});
    end
end

fid = fopen(outFile,'w');
fprintf(fid,'@startuml %s\nhide empty description\n', smName);
writeConfig(fid, vars);
writeLevel(fid, ch, ch, '', G, C);
for i = find(G.keep & ~cellfun(@isempty, G.src))'
    fprintf(fid,'%s --> %s%s\n', G.src{i}, G.dst{i}, transLabel(G, i, C, {}));
end
fprintf(fid,'@enduml\n');
fclose(fid);
fprintf('Exportiert: %s -> %s (%d Junctions zusammengefasst)\n', ...
        ch.Path, outFile, numel(G.removed));
fprintf('Code erzeugen: ss.cli run --no-ask -b %s   (-> %s.cpp / %s.hpp)\n', ...
        outFile, smName, smName);
end

% -------------------------------------------------------------------------
function G = buildGraph(ch, isML)
% Transitionen als Kantenliste; danach Durchgangs-Junctions entfernen.
tr = ch.find('-isa','Stateflow.Transition');
n  = numel(tr);
% Nach Stateflow-Ausführungsreihenfolge sortieren (sort ist stabil); die
% Nummer selbst wird zusätzlich als "N." ins Label geschrieben.
ord = zeros(n, 1);
for i = 1:n
    try, ord(i) = tr(i).ExecutionOrder; catch, ord(i) = 0; end
end
[G.ord, idx] = sort(ord);
tr = tr(idx);
G.src = repmat({''}, n, 1);   % '' = Default-Transition
G.dst = repmat({''}, n, 1);
G.lab = repmat({''}, n, 1);   % Stateflow-Label, einzeilig, ohne Kommentare
G.par = zeros(n, 1);          % Id des Elternelements (für Default-Transitionen)
G.keep = true(n, 1);
G.removed = {};

for i = 1:n
    t = tr(i);
    if isempty(t.Destination), G.keep(i) = false; continue; end
    if ~isempty(t.Source), G.src{i} = pid(t.Source); end
    G.dst{i} = pid(t.Destination);
    G.lab{i} = cleanLabel(t.LabelString, isML);
    G.par(i) = t.up.Id;
end

changed = true;
while changed
    changed = false;
    js = unique(G.dst(G.keep & startsWith(G.dst, 'J')));
    for k = 1:numel(js)
        J    = js{k};
        ins  = find(G.keep & strcmp(G.dst, J));
        outs = find(G.keep & strcmp(G.src, J));
        if isempty(ins) || any(ismember(ins, outs)), continue; end
        if numel(outs) == 1 && isempty(G.lab{outs})
            % ein bedingungsloser Ausgang -> alle Eingänge direkt umleiten
            G.dst(ins) = G.dst(outs);
        elseif numel(ins) == 1 && numel(outs) == 1 && isempty(G.lab{ins})
            % Kette ohne Label am Eingang -> Label vom Ausgang übernehmen
            G.dst{ins} = G.dst{outs};
            G.lab{ins} = G.lab{outs};
        elseif numel(ins) == 1 && numel(outs) == 1 && ...
               isCond(G.lab{ins}) && isCond(G.lab{outs})
            % zwei reine Bedingungen hintereinander -> verunden
            [~, c1] = splitLabel(G.lab{ins});
            [~, c2] = splitLabel(G.lab{outs});
            G.dst{ins} = G.dst{outs};
            G.lab{ins} = sprintf('[(%s) && (%s)]', c1, c2);
        else
            continue
        end
        G.keep(outs) = false;
        G.removed{end+1} = J;
        changed = true;
        break
    end
end
end

% -------------------------------------------------------------------------
function T = findTimers(ch, G)
% Zustände mit after()/before() an ausgehenden Transitionen merken sich
% beim Betreten die Zeit in einer eigenen Variablen.
T = containers.Map();
for i = find(G.keep & startsWith(G.src, 'S'))'
    if ~isempty(regexp(G.lab{i}, '\<(after|before)\s*\(', 'once'))
        s = ch.find('-isa','Stateflow.State','Id',str2double(G.src{i}(2:end)));
        T(G.src{i}) = ['t_entry_' uname(ch, s)];
    end
end
end

% -------------------------------------------------------------------------
function [vars, init] = chartData(ch, isML)
% Chart-Daten als {C++-Typ, Name}, sortiert nach Scope, plus Initialwerte.
d = ch.find('-isa','Stateflow.Data');
[~, u] = unique({d.Name}, 'stable');
d = d(u);
scopes = {'Input','Output','Local','Constant','Parameter'};
[~, k] = sort(arrayfun(@(x) find([strcmp(scopes, x.Scope) true], 1), d));
d = d(k);
vars = cell(numel(d), 2);
init = {};
guessed = {};
for i = 1:numel(d)
    [vars{i,1}, ok] = cType(d(i).DataType);
    vars{i,2} = d(i).Name;
    if ~ok, guessed{end+1} = sprintf('%s (%s)', d(i).Name, d(i).DataType); end %#ok<AGROW>
    v = strtrim(d(i).Props.InitialValue);
    if ~isempty(v), init{end+1} = mlStmt([d(i).Name ' = ' v], isML); end %#ok<AGROW>
end
if ~isempty(guessed)
    fprintf('Hinweis: Typ nicht ableitbar, als double angenommen:\n  %s\n', ...
            strjoin(guessed, sprintf('\n  ')));
end
end

function [t, ok] = cType(dt)
ok = true;
ml = {'double','single','boolean','int8','int16','int32','int64', ...
      'uint8','uint16','uint32','uint64'};
cc = {'double','float','bool','int8_t','int16_t','int32_t','int64_t', ...
      'uint8_t','uint16_t','uint32_t','uint64_t'};
k = find(strcmp(ml, strtrim(dt)), 1);
if ~isempty(k), t = cc{k}; return, end
tok = regexp(dt, '^\s*fixdt\(\s*([01])\s*,\s*(8|16|32|64)\s*,\s*0\s*[,)]', 'tokens', 'once');
if ~isempty(tok)
    t = sprintf('%sint%s_t', repmat('u', 1, tok{1} == '0'), tok{2});
    return
end
t = 'double';
ok = false;
end

% -------------------------------------------------------------------------
function writeConfig(fid, vars)
% StateSmith-Konfiguration als TOML im PlantUML-Kommentar (PlantUML ignoriert ihn).
fprintf(fid, '/''! $CONFIG : toml\n[SmRunnerSettings]\ntranspilerId = "Cpp"\n\n');
fprintf(fid, '[RenderConfig]\nAutoExpandedVars = """\n');
for i = 1:size(vars, 1)
    fprintf(fid, '%s %s;\n', vars{i,:});
end
fprintf(fid, '"""\n''/\n');
end

% -------------------------------------------------------------------------
function writeLevel(fid, ch, parent, ind, G, C)
isChild = @(o) o.up.Id == parent.Id;

% Junctions (vor den Default-Transitionen deklarieren)
for j = ch.find('-isa','Stateflow.Junction')'
    if isChild(j) && ~ismember(pid(j), G.removed)
        fprintf(fid,'%sstate %s <<choice>>\n', ind, pid(j));
    end
end

% Default-Transitionen -> [*]; an der Wurzel zusätzlich die Initialwerte
pre = {};
if parent.Id == ch.Id, pre = C.init; end
for i = find(G.keep & cellfun(@isempty, G.src) & G.par == parent.Id)'
    fprintf(fid,'%s[*] --> %s%s\n', ind, G.dst{i}, transLabel(G, i, C, pre));
end

% Zustände
kids = ch.find('-isa','Stateflow.State');
kids = kids(arrayfun(isChild, kids));
for k = 1:numel(kids)
    s = kids(k);
    if k > 1 && strcmp(parent.Decomposition,'PARALLEL_AND')
        fprintf(fid,'%s--\n', ind);                   % paralleler Bereich
    end
    fprintf(fid,'%sstate "%s" as %s', ind, s.Name, pid(s));
    if numel(s.find('-isa','Stateflow.State')) > 1    % hat Unterzustände
        fprintf(fid,' {\n');
        writeLevel(fid, ch, s, [ind '  '], G, C);
        fprintf(fid,'%s}\n', ind);
    else
        fprintf(fid,'\n');
    end
    writeActions(fid, s, ind, C);
end
end

% -------------------------------------------------------------------------
function writeActions(fid, s, ind, C)
% State-Label -> enter/do/exit-Blöcke. Zeilen ohne Schlüsselwort am Anfang
% sind in Stateflow entry- UND during-Aktionen ("en, du:").
kw = struct('en','enter', 'entry','enter', 'du','do', 'during','do', ...
            'ex','exit', 'exit','exit');
A  = struct('enter', {{}}, 'do', {{}}, 'exit', {{}});
p  = pid(s);
if isKey(C.timers, p)
    A.enter{end+1} = sprintf('%s = %s;', C.timers(p), C.tVar);
end
txt   = regexprep(s.LabelString, '\.\.\.[ \t]*\r?\n', ' ');   % Fortsetzungszeilen
lines = strsplit(txt, newline);
cur   = {'enter', 'do'};
for k = 2:numel(lines)
    ln  = lines{k};
    tok = regexp(ln, '^\s*(\w+(?:\s*,\s*\w+)*)\s*:(.*)$', 'tokens', 'once');
    if ~isempty(tok) && all(isfield(kw, strtrim(strsplit(tok{1}, ','))))
        cur = cellfun(@(w) kw.(w), strtrim(strsplit(tok{1}, ',')), 'UniformOutput', false);
        ln  = tok{2};
    elseif ~isempty(regexp(ln, '^\s*(on\s[^:]*|bind)\s*:', 'once'))
        warning('sf2puml:action', '%s: "%s" wird nicht übernommen.', s.Name, strtrim(ln));
        cur = {};
        continue
    end
    st = mlStmt(ln, C.isML);
    if isempty(st), continue, end
    for c = cur, A.(c{1}){end+1} = st; end
end
for c = {'enter', 'do', 'exit'}
    L = A.(c{1});
    if all(startsWith(L, '//')), continue, end       % leer oder nur Kommentare
    if isscalar(L) && ~contains(L{1}, '//')
        fprintf(fid, '%s%s : %s / %s\n', ind, p, c{1}, L{1});
    else
        fprintf(fid, '%s%s : %s / {\n', ind, p, c{1});
        for k = 1:numel(L), fprintf(fid, '%s%s :   %s\n', ind, p, L{k}); end
        fprintf(fid, '%s%s : }\n', ind, p);
    end
end
end

% -------------------------------------------------------------------------
function s = transLabel(G, i, C, pre)
% Stateflow-Label "event[cond]{condAction}/transAction" -> StateSmith-Label
% "N. trigger [guard] / { action }". Bedingungs- und Transitionsaktion
% werden zusammengelegt (beide laufen in StateSmith nach dem Verlassen).
[ev, cond, ca, ta] = splitLabel(G.lab{i});
src = G.src{i};
if isKey(C.timers, src), cond = temporal(cond, C.timers(src), C.tVar); end
if ~isempty(regexp(cond, '\<(after|before|at|every|duration|temporalCount)\s*\(', 'once'))
    warning('sf2puml:temporal', 'Temporaloperator nicht umgesetzt: %s', cond);
end
cond = mlToC(cond, C.isML);
act  = [pre, actionStmts(ca, C.isML), actionStmts(ta, C.isML)];
parts = {};
if startsWith(src, 'S') || (startsWith(src, 'J') && ~isempty(cond))
    parts{end+1} = sprintf('%d.', G.ord(i));  % else-Zweig einer Choice ohne Nummer
end
if startsWith(src, 'S') && isempty(ev) && isempty(cond)
    ev = 'do';                                % StateSmith verlangt hier einen Trigger
end
if ~isempty(ev),   parts{end+1} = ev; end
if ~isempty(cond), parts{end+1} = ['[' cond ']']; end
if ~isempty(act),  parts{end+1} = ['/ { ' strjoin(act, ' ') ' }']; end
if isempty(parts), s = ''; else, s = [' : ' strjoin(parts, ' ')]; end
end

function [ev, cond, ca, ta] = splitLabel(s)
ev = ''; cond = ''; ca = ''; ta = '';
k = find(ismember(s, '[{/'), 1);
if isempty(k), ev = strtrim(s); return, end
ev = strtrim(s(1:k-1));
s  = strtrim(s(k:end));
if startsWith(s, '['), [cond, s] = bracket(s, '[', ']'); end
if startsWith(s, '{'), [ca, s]   = bracket(s, '{', '}'); end
if startsWith(s, '/'), ta = strtrim(s(2:end)); end
end

function [inner, rest] = bracket(s, o, c)
k = find(cumsum((s == o) - (s == c)) == 0, 1);
if isempty(k), k = numel(s) + 1; end
inner = strtrim(s(2:k-1));
rest  = strtrim(s(k+1:end));
end

function tf = isCond(lab)
[ev, cond, ca, ta] = splitLabel(lab);
tf = isempty(ev) && ~isempty(cond) && isempty(ca) && isempty(ta);
end

function c = temporal(c, t0, tVar)
% after/before(N, sec|msec|usec) -> Zeit seit Betreten des Quellzustands
scale = struct('sec', '', 'msec', '/1000.0', 'usec', '/1e6');
op    = struct('after', '>=', 'before', '<');
[tok, m] = regexp(c, '\<(after|before)\s*\(\s*([^,()]+?)\s*,\s*(sec|msec|usec)\s*\)', ...
                  'tokens', 'match');
for k = 1:numel(tok)
    n = tok{k}{2};
    if isempty(regexp(n, '^[\d.]+$', 'once')), n = ['(' n ')']; end
    c = strrep(c, m{k}, sprintf('(%s - %s %s %s%s)', tVar, t0, op.(tok{k}{1}), ...
                                n, scale.(tok{k}{3})));
end
end

function c = actionStmts(code, isML)
code = strtrim(code);
if startsWith(code, '{') && endsWith(code, '}'), code = strtrim(code(2:end-1)); end
if isempty(code), c = {}; else, c = {mlStmt(code, isML)}; end
end

% -------------------------------------------------------------------------
function s = cleanLabel(txt, isML)
% Transitionslabel einzeilig machen; MATLAB-Kommentare entfernen.
lines = strsplit(txt, newline);
if isML, lines = regexprep(lines, '%.*$', ''); end
lines = regexprep(lines, '\.\.\.\s*$', '');
s = strtrim(strjoin(lines, ' '));
if strcmp(s, '?'), s = ''; end
end

function s = mlStmt(line, isML)
% Eine Zeile Aktionscode nach C++; Kommentare bleiben als // erhalten.
s   = strtrim(line);
com = '';
if isML
    k = find(s == '%', 1);
    if ~isempty(k), com = strtrim(s(k+1:end)); s = strtrim(s(1:k-1)); end
end
s = mlToC(s, isML);
if endsWith(s, ',')
    s(end) = ';';
elseif ~isempty(s) && ~endsWith(s, {';', '{', '}'})
    s(end+1) = ';';
end
if ~isempty(com), s = strtrim([s ' // ' com]); end
end

function c = mlToC(c, isML)
if isML
    c = strrep(c, '~=', '!=');
    c = strrep(c, '~', '!');
end
end

% -------------------------------------------------------------------------
function n = uname(ch, o)
% Eindeutiger Name über die Hierarchie, z.B. OneOrMoreLanesBlocked_AlertDriver
n = o.Name;
p = o.up;
while p.Id ~= ch.Id
    n = [p.Name '_' n];
    p = p.up;
end
end

function s = pid(o)
if isa(o,'Stateflow.Junction')
    s = sprintf('J%d', o.Id);
else
    s = sprintf('S%d', o.Id);
end
end
