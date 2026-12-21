# Standing rules for this repository

Read `NOTES.md` first in every session: it is the hand-off, updated at the
end of each session. Keep it current when a session ends.

## Git
- Develop, commit and push only on the branch the session names; push with
  `git push -u origin <branch>`. Never push elsewhere. No pull request
  unless asked.
- Commit as the author of the last commit on the branch that is not a
  merge, since a merge made on GitHub carries the user's own identity:
  `git -c user.name="$(git log -1 --no-merges --format=%an)" -c user.email="$(git log -1 --no-merges --format=%ae)" commit`.
  End the message with the attribution lines the session gives. No model
  identifiers in code or docs.
- A code commit needs the full suite green first:
  `octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; runAllTests"`
  (25 to 30 min; run it in the background with the largest timeout). Remove
  the stray `octave-workspace` before committing.
- Whenever a root or deploy file changes, run
  `octave --no-gui --quiet --eval "addpath('tools/octave_shim'); addpath(fullfile(pwd, 'tools')); octaveHeadless(); same = deployEquivalence(); disp(same)"`.
  The tools folder goes on the path first: `octaveHeadless` changes directory.

## Files
- Most files in `deploy/` are the root copies with `sed 's/ % ELSE:.*$//'`,
  `SPF_protectedNav.m`, `STRUCT_SPF.m` and `SPF_monitorPool.m` among them.
  Seven are distinct files with their own shorter headers: `CST_spfParam.m`,
  `CST_spfMode.m`, `SPF_cpiMonitor.m`, `SPF_ssMonitor.m`,
  `SPF_revalidation.m`, `SPF_insCoast.m` and `SPF_gate.m`. Edit those
  directly, never overwrite them.
- Runtime code: camelCase, ALL CAPS constants, `SPF_` `STRUCT_` `CST_`
  prefixes, no nargin, varargin, return or persistent, element loops for
  Coder, every `if` with an else or an `end % ELSE:` comment in the root
  copies, readable printouts.
- The host runs MATLAB and the suite runs Octave: nothing that Octave
  alone accepts. No comment-only or blank line inside a statement
  continued with `...`; a comment line there is written `... % text`.
  `tests/test_matlabSyntax.m` checks every file for it.

## Confidentiality
- The user's host code, IMU model, measurement functions, feedback and
  constants are personal designs. Nothing from them, no code, no names of
  their functions, no values of their constants, goes into the repository
  or its docs. Docs describe host behaviour generically only.

## What the work is for
- The gate is an addition to an existing navigation system, not the
  system. The main point of the work is to help the navigation system
  detect spoofed data in the GNSS. A question is looked at from the
  navigation system's point of view, not the gate's.
- The user's word: the navigation handles even kilometres of error, and
  a working system with an error is preferred to a stopped one. Read
  as: the harm to weigh is a hold that keeps the GNSS out of the nav,
  how often and how long, not the size of an error that is followed.
  The user is not asked what error the navigation can bear.

## Working style
- Brief answers, tables where the content is parallel, no parentheses, no
  em-dashes. One change per run. No mechanism without a measured need.
  Constants are never fitted to a trajectory. Follow the article where it
  benefits the gate. Say plainly when an earlier reading was wrong.
- Nothing is built on a proposal before the user says yes in words. A
  question left unanswered is not a yes, and neither is data the user
  sends in reply: the user talks an idea through before time goes into
  building it. What the user asks for directly is done.
- A tool prints sections of short lines and tables that the eye can
  follow in the command window, not paragraphs. Explanations go into the
  tool's help text.
