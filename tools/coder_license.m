function [ok, reason] = coder_license(product)
%CODER_LICENSE The one licence condition of every test that calls MATLAB Coder or Simulink Coder (issue #111, ADR-0006 D39).
%   [ok, reason] = coder_license("matlab")    MATLAB Coder is licensed and codegen is on the path
%   [ok, reason] = coder_license("simulink")  MATLAB Coder and Simulink Coder are licensed
%   A test uses it as   [licensed, why] = coder_license("matlab"); testCase.assumeTrue(licensed, why);
%   When ok is false, reason starts with coder_license("prefix"). tools/run_tests.m reads that text from the
%   skipped test: check lists such a test as skipped and does not count it as failed. Any other reason for an
%   incomplete test stays a failure.
%   UCR_NO_CODER=1 in the environment forces ok = false (a reader without the licence, or the gate test of check).
%   [~, prefix] = coder_license("prefix") gives the prefix (ok is true).
    arguments
        product (1,1) string {mustBeMember(product, ["matlab", "simulink", "prefix"])}
    end
    prefix = "no Coder licence: ";
    ok = true;
    reason = "";   % only a failed condition carries the prefix, so a reused reason can never read as a skip
    if product == "prefix"
        reason = prefix;
        return
    end
    if getenv("UCR_NO_CODER") == "1"
        ok = false;
        reason = prefix + "UCR_NO_CODER=1";
    elseif ~(license("test", "MATLAB_Coder") == 1 && ~isempty(which("codegen")))
        ok = false;
        reason = prefix + "MATLAB Coder is not licensed";
    elseif product == "simulink" && ~(license("test", "Real-Time_Workshop") == 1 && license("checkout", "Real-Time_Workshop"))
        ok = false;
        reason = prefix + "Simulink Coder is not licensed";
    end
end
