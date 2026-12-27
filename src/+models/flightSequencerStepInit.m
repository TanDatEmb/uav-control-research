function s = flightSequencerStepInit(gains, sequence)
%FLIGHTSEQUENCERSTEPINIT Initial state of models.flightSequencerStep: of the mission or of the flight sequence, whichever runs.
%   sequence = k.flight_sequence; the field start_s marks the mission table, as in models.flightSequencerStep.
    if isfield(sequence, "start_s")
        s = ctrl.missionSetpointInit(gains);
    else
        s = ctrl.flightSequencerInit(gains, sequence);
    end
end
