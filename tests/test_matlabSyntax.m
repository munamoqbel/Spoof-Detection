function test_matlabSyntax()
%% test_matlabSyntax.m
% The suite runs under Octave, which accepts what the host's MATLAB refuses. This test reads every .m file of the
% repository as text, the Octave shim apart, and looks for what MATLAB would stop on:
% 1. A comment-only or a blank line inside a statement continued with three dots. MATLAB ends the statement on such
%    a line, so a struct call whose comment runs on to a line of its own does not parse there. Inside a continued
%    statement a comment line is written as a continuation line of its own: three dots, then the comment.
% 2. Operators and keywords only Octave has: an assignment joined to an operation, increment and decrement, the
%    exclamation mark, the hash, the end keywords with a suffix, unwind_protect, printf and its kin.
% Strings and comments are set aside first, so the text of a printout is not read as code.
% The check is tried on small texts of its own as well: each fault must be found and clean text must pass.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_matlabSyntax"
here = fileparts(mfilename('fullpath'));
files = listFiles(fullfile(here, '..'), {});
nCont = 0;  nTok = 0;
for i = 1:numel(files)
    [c, k] = scanText(fileread(files{i}), files{i}, true);
    nCont = nCont + c;  nTok = nTok + k;
end
fprintf('%d files read: %d comment-only or blank lines inside a continued statement, %d operators or keywords of Octave alone\n', ...
    numel(files), nCont, nTok);

% the check on texts of its own
q = char(39);  nl = char(10);
contBad   = ['s = struct( ...' nl '    ' q 'a' q ', 1, ...   % first' nl '                 % and on' nl '    ' q 'b' q ', 2);' nl];
contBlank = ['x = 1 + ...' nl nl '    2;' nl];
contGood  = ['s = struct( ...' nl '    ' q 'a' q ', 1, ...   % first' nl '             ... % and on' nl '    ' q 'b' q ', 2);' nl];
[c1, k1] = scanText(contBad, '', false);
[c2, k2] = scanText(contBlank, '', false);
[c3, k3] = scanText(contGood, '', false);
okCont = c1 == 1 && k1 == 0 && c2 == 1 && k2 == 0 && c3 == 0 && k3 == 0;
tokBad = {['x ' '+' '= 1;'], ['k' '+' '+;'], ['if a ' '!' '= b, end'], ['y = ' '!' 'x;'], ['end' 'if'], ['end' 'function'], ...
    ['pr' 'intf(' q '%d' q ', 3);'], ['x = 1;  ' '#' ' a comment']};
okTok = true;
for i = 1:numel(tokBad)
    [c, k] = scanText(tokBad{i}, '', false);
    okTok = okTok && c == 0 && k >= 1;
end
tokGood = {['fprintf(' q '%d ++ -- != # += endif' q ', 3);   % a comment with += and ! and # in it'], ...
    ['y = x' q ' * 2;  z = ' q 'a % b ...' q ';  w = [x' q '; y' q '];'], ...
    ['s = sprintf(' q 'it' q q 's %s' q ', t);  a = b(1:end-1) - -1;  c = ~d;  e = (f ~= g);'], ...
    ['r = ' '"' 'a ! b # c' '"' ';']};
for i = 1:numel(tokGood)
    [c, k] = scanText(tokGood{i}, '', false);
    okTok = okTok && c == 0 && k == 0;
end
fprintf('  the check on its own texts: continuation lines %d | operators and keywords %d\n', okCont, okTok);

if nCont == 0 && nTok == 0 && okCont && okTok && numel(files) > 50
    fprintf('=== test_matlabSyntax PASS ===\n');
else
    fprintf('=== test_matlabSyntax FAIL ===\n');
end
end

function [nCont, nTok] = scanText(txt, name, verbose)
% the two checks on one text; each finding is printed with its file and line when verbose
lines = regexp(txt, '\r?\n', 'split');
nCont = 0;  nTok = 0;  cont = false;
word = '(^|[^A-Za-z0-9_])';
pats = {'[\+\-\*/\^]=', '\+\+|--', '!', '#', ...
    [word '(endif|endfor|endwhile|endfunction|endswitch|end_try_catch|end_unwind_protect|unwind_protect)($|[^A-Za-z0-9_])'], ...
    [word '(printf|puts|fputs|fdisp)\s*\(']};
for k = 1:numel(lines)
    ln = lines{k};  s = strtrim(ln);
    quiet = isempty(s) || s(1) == '%';                       % a blank or a comment-only line
    [code, ell] = codeOf(ln);
    if cont
        if quiet
            nCont = nCont + 1;
            if verbose, fprintf('  %s line %d: a comment-only or blank line inside a continued statement: %s\n', name, k, s); end
        else
            cont = ell;
        end
    elseif ~quiet
        cont = ell;
    end
    for p = 1:numel(pats)
        if ~isempty(regexp(code, pats{p}, 'once'))
            nTok = nTok + 1;
            if verbose, fprintf('  %s line %d: an operator or keyword of Octave alone: %s\n', name, k, s); end
        end
    end
end
end

function [code, ell] = codeOf(ln)
% the code of a line with the contents of its strings blanked, and whether it ends in a continuation mark. A quote
% opens a string unless the character right before it is of a name, a closing bracket, a quote or a dot, where it is
% a transpose
n = numel(ln);  code = blanks(n);  ell = false;  inS = false;  inD = false;  i = 1;  stop = false;
while (i <= n) && ~stop
    c = ln(i);
    if inS
        if c == char(39)
            if (i < n) && (ln(i + 1) == char(39))
                i = i + 1;                                   % a doubled quote inside the string
            else
                inS = false;  code(i) = c;
            end
        end
    elseif inD
        if c == '"'
            if (i < n) && (ln(i + 1) == '"')
                i = i + 1;
            else
                inD = false;  code(i) = c;
            end
        end
    elseif c == '%'
        stop = true;
    elseif (i + 2 <= n) && strcmp(ln(i:i + 2), '...')
        ell = true;  stop = true;
    else
        if c == char(39)
            before = ' ';
            if i > 1, before = ln(i - 1); end
            isName = (before >= '0' && before <= '9') || (before >= 'a' && before <= 'z') || (before >= 'A' && before <= 'Z');
            if ~(isName || any(before == ['_)]}.' char(39)]))
                inS = true;
            end
        elseif c == '"'
            inD = true;
        end
        code(i) = c;
    end
    i = i + 1;
end
end

function [files] = listFiles(folder, files)
% every .m file under the folder, the Octave shim and the hidden folders apart
d = dir(folder);
for i = 1:numel(d)
    name = d(i).name;
    if isempty(name) || name(1) == '.' || strcmp(name, 'octave_shim')
        continue
    end
    full = fullfile(folder, name);
    if d(i).isdir
        files = listFiles(full, files);
    elseif numel(name) > 2 && strcmp(name(end - 1:end), '.m')
        files{end + 1} = full; %#ok<AGROW>
    end
end
end
