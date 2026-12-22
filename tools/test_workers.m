function workers = test_workers(nFiles, freeGiB, hasPool)
%TEST_WORKERS How many worker processes run the tests (issue #100, ADR-0006 D69); 1 means no pool.
%   workers = test_workers(nFiles) for nFiles test files. 1 without Parallel Computing Toolbox, while a pool is open
%   (it is the user's), or for fewer than 8 files (starting the pool would cost more than it saves; this also keeps
%   a check that runs inside a test, tests/checkGateTest.m, from opening one).
%   Memory sets the count, not the cores: each worker needs GibPerWorker and ReserveGib stay free. A machine with 16 GB
%   gets 1: two workers there filled the swap and saved next to nothing.
%   The environment variable UCR_TEST_WORKERS (a whole number from 1) sets the count instead of the memory rule.
%   test_workers(nFiles, freeGiB, hasPool) takes the free memory and the toolbox answer as inputs (tests).
    GibPerWorker = 5;     % measured: a worker grows to 3.9 to 4.7 GiB over the full suite
    ReserveGib = 1.5;
    MaxWorkers = 6;       % physical performance cores of the reference laptop
    if nargin < 2
        freeGiB = availableGiB();
    end
    if nargin < 3
        hasPool = canUseParallelPool() && isempty(gcp("nocreate"));
    end
    if ~hasPool || nFiles < 8
        workers = 1;
        return
    end
    asked = string(getenv("UCR_TEST_WORKERS"));
    if asked ~= ""
        workers = str2double(asked);
        if ~(isfinite(workers) && workers >= 1 && workers == fix(workers))
            error("test_workers:count", "UCR_TEST_WORKERS is ""%s"", not a whole number from 1.", asked);
        end
        return
    end
    workers = max(1, min(MaxWorkers, floor((freeGiB - ReserveGib) / GibPerWorker)));
end

function gib = availableGiB()
    % Linux: MemAvailable. Elsewhere unknown, so no pool unless UCR_TEST_WORKERS asks for one.
    gib = 0;
    if isfile("/proc/meminfo")
        kib = regexp(fileread("/proc/meminfo"), 'MemAvailable:\s*(\d+)', "tokens", "once");
        if ~isempty(kib)
            gib = str2double(kib{1}) / 2^20;
        end
    end
end
