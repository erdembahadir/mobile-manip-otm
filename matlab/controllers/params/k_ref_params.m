function P = k_ref_params()
%K_REF_PARAMS  k_ref = REFERENCE / TEMPLATE controller (port of the Python on-the-move test controller). Not one of the compared methods K1..K5.
%   Resolved-rate DLS with base-velocity feed-forward. Everything it uses is in motm_params_common.
    P = motm_params_common();
end
