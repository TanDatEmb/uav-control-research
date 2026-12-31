function [centre_s, frequency_hz, level_db] = timeFrequency(time_s, y)
%TIMEFREQUENCY Power over time and frequency of each column of y: a short-time spectrum, as in PX4 Flight Review (issue #408).
%   [centre_s, frequency_hz, level_db] = viz.timeFrequency(time_s, y) cuts y (N x M, even steps in time_s) into Hann windows of about
%   one second (a power of two of samples, 64 to 1024), a quarter of a window apart, and takes fft of each. level_db is
%   F x T x M: the power spectral density in dB re (unit of y)^2/Hz, the mean of each window removed. frequency_hz runs from 0 to
%   half the sample rate, centre_s holds the middle of each window. A log shorter than 64 samples gives empty arrays.
%   No toolbox: fft only.
    arguments
        time_s (:, 1) double
        y (:, :) double
    end
    h = median(diff(time_s)); n = size(y, 1);
    size_ = min(1024, max(64, 2^round(log2(1 / h))));
    centre_s = zeros(0, 1); frequency_hz = zeros(0, 1); level_db = zeros(0, 0, size(y, 2));
    if n < size_ || ~isfinite(h) || h <= 0, return, end
    hop = size_ / 4; from = 1:hop:n - size_ + 1; count = numel(from);
    w = 0.5 - 0.5 * cos(2 * pi * (0:size_ - 1).' / size_);
    scale = 2 / (sum(w .^ 2) / h);   % one-sided density: 2 |X|^2 / (fs sum(w^2))
    half = size_ / 2 + 1; level_db = zeros(half, count, size(y, 2));
    for m = 1:size(y, 2)
        for k = 1:count
            piece = y(from(k):from(k) + size_ - 1, m); piece = (piece - mean(piece)) .* w;
            power = abs(fft(piece)) .^ 2 * scale;
            level_db(:, k, m) = 10 * log10(max(power(1:half), 1e-30));
        end
    end
    frequency_hz = (0:half - 1).' / (size_ * h); centre_s = time_s(from) + (size_ - 1) * h / 2;
end
