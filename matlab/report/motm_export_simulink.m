function motm_export_simulink(outDir)
%MOTM_EXPORT_SIMULINK  programmatic PNG + SVG export of the harness and of every controller: top level and the K-specific control-law subsystem.
    if nargin < 1, outDir = fullfile(getenv('HOME'), 'omron_ws', 'progress_report', 'simulink'); end
    if ~isfolder(outDir), mkdir(outDir); end
    motm_paths(); motm_buses();
    models = {'motm_harness', 'k_ref', 'k1_pid', 'k2_pinv', 'k3_qp', 'k4_mpc', 'k5_smc'};
    for i = 1:numel(models)
        m = models{i}; load_system(m);
        exportSys(m, fullfile(outDir, [m '_ust_seviye']));
        if ~strcmp(m, 'motm_harness')
            subs = find_system(m, 'SearchDepth', 1, 'BlockType', 'SubSystem');
            for j = 1:numel(subs)
                nm = get_param(subs{j}, 'Name');
                if startsWith(nm, '3 Control law')
                    exportSys(subs{j}, fullfile(outDir, [m '_kontrol_yasasi']));
                end
            end
        end
        close_system(m, 0);
    end
    fprintf('Simulink figures written to %s\n', outDir);
end

function exportSys(sys, base)
    print(['-s' sys], '-dpng', '-r200', [base '.png']);
    print(['-s' sys], '-dsvg', [base '.svg']);
end
