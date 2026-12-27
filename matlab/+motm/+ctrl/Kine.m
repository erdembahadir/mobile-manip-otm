classdef Kine < handle
%MOTM.CTRL.KINE  FK / geometric Jacobian of the TM5S arm from the imported rigidBodyTree (matlab/motm.urdf), in the arm-base frame (tm_base).
%   (whole imported tree; wheels etc. are not part of the tcp chain)
%   fkjac(q) -> T (4x4, tm_base -> tcp) and J (6x6, rows [v; w] of the TCP origin, columns = tm_joint_1..6) - the same conventions as the
%   Python Kin.fk / controller Jacobian (checked by motm_kin_check.m). T_ab = base_footprint -> tm_base (constant), lo/hi = soft joint limits.
    properties (SetAccess = private)
        tree, idx, qfull, T_ab, lo, hi
    end
    methods
        function obj = Kine(softLimit)
            if nargin < 1, softLimit = 0.02; end
            obj.tree = motm_robot();
            obj.qfull = homeConfiguration(obj.tree);
            obj.T_ab = getTransform(obj.tree, obj.qfull, 'tm_base', 'base_footprint');
            names = {}; lim = [];
            for b = 1:obj.tree.NumBodies
                j = obj.tree.Bodies{b}.Joint;
                if ~strcmp(j.Type, 'fixed'), names{end+1} = j.Name; lim(end+1, :) = j.PositionLimits; end %#ok<AGROW>
            end
            obj.idx = zeros(1, 6);
            for i = 1:6, obj.idx(i) = find(strcmp(names, sprintf('tm_joint_%d', i))); end
            obj.lo = lim(obj.idx, 1) + softLimit; obj.hi = lim(obj.idx, 2) - softLimit;
        end
        function [T, J] = fkjac(obj, q)
            qf = obj.qfull; qf(obj.idx) = q;
            T = getTransform(obj.tree, qf, 'tcp', 'tm_base');
            Jm = geometricJacobian(obj.tree, qf, 'tcp');          % [w; v] in the root frame (base_footprint); the arm-base frame is only translated/rotated by the constant mount
            R = obj.T_ab(1:3, 1:3)';
            J = [R * Jm(4:6, obj.idx); R * Jm(1:3, obj.idx)];
        end
    end
end
