motm_paths(); motm_buses();
load_system('motm_harness'); set_param('motm_harness/controller','ModelName','k3_qp');
out=fullfile(getenv('HOME'),'omron_ws','progress_report','simulink','motm_harness_ust_seviye');
print('-smotm_harness','-dpng','-r200',[out '.png']); print('-smotm_harness','-dsvg',[out '.svg']);
close_system('motm_harness',0); disp('ok');
