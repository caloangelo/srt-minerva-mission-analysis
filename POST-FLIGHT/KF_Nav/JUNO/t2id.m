function [idx] = t2id(times, tspan)
    idx = find(tspan==times);
    if isempty(idx)
        idx = 1;
        % error('time index not in tspan')
    end
end