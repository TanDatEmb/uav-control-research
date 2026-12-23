% Project shortcut "Run campaign": fly every first-flight case and check it against docs/requirements.csv.
% campaign_results has one row per case, campaign_gates one row per limit.
disp("Flying the campaign, this takes several minutes...");
[campaign_results, campaign_gates] = run_campaign();
disp(campaign_results(:, ["name", "pass", "failed", "error", "wall_s"]));
