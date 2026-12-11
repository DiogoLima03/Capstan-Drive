function ok = check_startup(maxAgeHours)
%CHECK_STARTUP Warn if the start-up sequence (startup_capstan) has not been run recently.
%   ok = check_startup(12) returns false (and warns) when no start-up state exists
%   or it is older than maxAgeHours. Note: after every power-up of the C5-E the
%   encoder index must be passed again, whatever this file says.
if nargin < 1, maxAgeHours = 12; end
f = startup_state_file();
ok = false;
if ~isfile(f)
    warning('capstan:startup', 'No start-up done yet. Run startup_capstan first.');
    return
end
s = load(f, 'state');
age = hours(datetime('now') - s.state.time);
if age > maxAgeHours
    warning('capstan:startup', 'Last start-up was %.1f h ago (%s). Run startup_capstan again.', ...
        age, datestr(s.state.time));
    return
end
fprintf('[startup] Last start-up %s, centre %.4f rad. If the C5-E was powered off since, run startup_capstan again.\n', ...
    datestr(s.state.time), s.state.center);
ok = true;
end
