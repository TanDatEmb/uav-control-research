function wrench = externalWrench(wrench, events, k)
%EXTERNALWRENCH Constant external wrench plus the wrench events active at one plant step (ExternalWrench bus).
%   wrench = plant.externalWrench(wrench, events, k) adds to wrench (force_frd_n 3x1 N, torque_frd_nm 3x1 N m, FRD at the
%   body origin) every event e with events.start_step(e) <= k < events.end_step(e). k counts plant steps from 0. events
%   (models.loopSetup): start_step and end_step 1xE, force_frd_n and torque_frd_nm 3xE. Overlapping events add up.
    for e = 1:numel(events.start_step)
        if k >= events.start_step(e) && k < events.end_step(e)
            wrench.force_frd_n = wrench.force_frd_n + events.force_frd_n(:, e);
            wrench.torque_frd_nm = wrench.torque_frd_nm + events.torque_frd_nm(:, e);
        end
    end
end
