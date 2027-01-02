function setup_check_vehicle(D, v)
%SETUP_CHECK_VEHICLE Every value of the vehicle v is a finite number inside its limits (issue #405).
%   setup_check_vehicle(D, v): D from tools/setup_description.m, v as D.vehicle.defaults. Whether such a vehicle can fly is another
%   question (tools/vehicle_derived.m). Error id: setup:limit.
    d = D.vehicle;
    for i = 1:height(d.table)
        row = d.table(i, :);
        value = v.(row.name);
        if ~(isa(value, "double") && isreal(value) && isequal(size(value), size(d.defaults.(row.name))) && all(isfinite(value)) && all(value >= row.min) && all(value <= row.max))
            error("setup:limit", "%s must be %.4g to %.4g %s.", row.label, row.min, row.max, row.unit);
        end
    end
end
