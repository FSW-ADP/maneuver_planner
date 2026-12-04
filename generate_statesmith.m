function generate_statesmith(modelFile, chartName, outName, outDir)
% GENERATE_STATESMITH  Stateflow-Chart -> PlantUML -> C++ (StateSmith) in einem Schritt.
%
% Aufruf in MATLAB:
%   generate_statesmith                                   % maneuver_planner_sm.slx, 'Behaviour States'
%   generate_statesmith('modell.slx', 'Chartname')
%   generate_statesmith('modell.slx', 'Chartname', 'name') % -> name.puml/.cpp/.hpp/.sim.html
%   generate_statesmith('modell.slx', 'Chartname', '', 'ordner')
%
% Aus dem Terminal (ohne offene MATLAB-Oberfläche):
%   matlab -batch generate_statesmith
%
% Die Dateien landen im Ordner statesmith/ neben diesem Skript (den der Build
% verwendet), oder in outDir. Ohne 3. Argument heißen sie wie das Modell; das
% ist auch der Name der C++-Klasse. Benötigt sf2puml.m und ss.cli
% (StateSmith, https://github.com/StateSmith/StateSmith).

arguments
    modelFile (1,:) char = 'maneuver_planner_sm.slx'
    chartName (1,:) char = 'Behaviour States'
    outName   (1,:) char = ''
    outDir    (1,:) char = fullfile(fileparts(mfilename('fullpath')), 'statesmith')
end

% Modell suchen: wie angegeben, sonst neben diesem Skript
if ~isfile(modelFile)
    modelFile = fullfile(fileparts(mfilename('fullpath')), modelFile);
end
if ~isfile(modelFile)
    error('Modell nicht gefunden: %s', modelFile);
end
d = dir(modelFile);
[~, mdl] = fileparts(d.name);
if isempty(outName), outName = mdl; end
if ~isfolder(outDir), mkdir(outDir); end
folder = outDir;
pumlFile = fullfile(folder, [outName '.puml']);

% 1) Stateflow -> PlantUML
fprintf('== 1/2 Stateflow -> PlantUML ==\n');
sf2puml(fullfile(d.folder, d.name), pumlFile, chartName);

% 2) PlantUML -> C++ mit StateSmith
fprintf('== 2/2 StateSmith ==\n');
ss = findStateSmith();
% MATLAB setzt eigene Bibliothekspfade, die externe Programme stören können.
cmd = sprintf('env -u LD_LIBRARY_PATH "%s" run --no-ask --no-csx -b "%s" 2>&1', ss, pumlFile);
[status, out] = system(cmd);
out = regexprep(out, '\x1B\[[0-9;]*[A-Za-z]', '');   % Terminalfarben entfernen
if status ~= 0 || ~contains(out, 'Finished normally')
    fprintf('%s\n', out);
    error('StateSmith ist fehlgeschlagen (Ausgabe oben).');
end

fprintf('Fertig. Erzeugt in %s:\n', folder);
for ext = {'.puml', '.cpp', '.hpp', '.sim.html'}
    fprintf('  %s%s\n', outName, ext{1});
end
end

% -------------------------------------------------------------------------
function ss = findStateSmith()
[status, out] = system('env -u LD_LIBRARY_PATH sh -c "command -v ss.cli"');
ss = strtrim(out);
if status ~= 0 || isempty(ss)
    ss = '/usr/local/bin/ss.cli';                     % üblicher Installationsort
end
if ~isfile(ss)
    error(['ss.cli (StateSmith) nicht gefunden. Installation: ' ...
           'https://github.com/StateSmith/StateSmith/wiki/ss.cli']);
end
end
