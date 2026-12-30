function mode = pMode(p)
%PMODE The switches that decide which fields of k the blocks mc_pos_control and flight_sequencer read, a constant in both (issue #354).
    mode = struct("sequence", p.sequence, "position_loop", p.position_loop, "dt3", p.dt3);
end
