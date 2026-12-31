function [centre_s, frequency_hz, level_db] = timeFrequency(time_s, y)
%TIMEFREQUENCY Power over time and frequency of each column of y: a short-time spectrum, as in PX4 Flight Review (issue #408).
%   [centre_s, frequency_hz, level_db] = viz.timeFrequency(time_s, y) cuts y (N x M, even steps in time_s) into Hann windows of about
%   one second (a power of two of samples, 64 to 1024), a quarter of a window apart, and takes fft of each. level_db is
%   F x T x M: the power spectral density in dB re (unit of y)^2/Hz, the mean of each window removed. frequency_hz runs from 0 to
%   half the sample rate, centre_s holds the middle of each window. A log shorter than one window (64 to 1024 samples) gives empty arrays. A cell
%   with no power is -300 dB (the floor of 1e-30); NaN in y gives NaN.
%   No toolbox: fft only.
    arguments
        time_s (:, 1) double
        y (:, :) double
    end
    centre_s = zeros(0, 1); frequency_hz = zeros(0, 1); level_db = zeros(0, 0, size(y, 2));
    n = size(y, 1); h = median(diff(time_s));
    if numel(time_s) ~= n, error("viz:timeFrequency", "time_s and y must have the same number of rows."); end
    if n < 2 || ~isfinite(h) || h <= 0, return, end
    size_ = min(1024, max(64, 2^round(log2(1 / h))));
    if n < size_, return, end
    hop = size_ / 4; from = 1:hop:n - size_ + 1; count = numel(from);
    w = 0.5 - 0.5 * cos(2 * pi * (0:size_ - 1).' / size_);
    scale = 2 / (sum(w .^ 2) / h);   % one-sided density: 2 |X|^2 / (fs sum(w^2)), but 1 for DC and Nyquist, which have no mirror image
    half = size_ / 2 + 1; level_db = zeros(half, count, size(y, 2));
    for m = 1:size(y, 2)
        for k = 1:count
            piece = y(from(k):from(k) + size_ - 1, m); piece = (piece - mean(piece)) .* w;
            power = abs(fft(piece)) .^ 2 * scale; power = power(1:half); power([1 half]) = power([1 half]) / 2;
            power(power < 1e-30) = 1e-30;   % the floor; a NaN is not below it and stays
            level_db(:, k, m) = 10 * log10(power);
        end
    end
    frequency_hz = (0:half - 1).' / (size_ * h); centre_s = 0.5 * (time_s(from) + time_s(from + size_ - 1));
end
