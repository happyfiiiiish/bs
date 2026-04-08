classdef PriorityQueue < handle
    properties (Access = private)
        elements = struct('pos', {}, 'fscore', {});  % 确保字段名正确
    end
    
    methods
        function enqueue(obj, pos, fscore)
            newElement = struct('pos', pos, 'fscore', fscore);  % 正确构建结构体
            obj.elements = [obj.elements; newElement];
            [~, idx] = sort([obj.elements.fscore]);
            obj.elements = obj.elements(idx);
        end
        
        function [pos, fscore] = dequeue(obj)  % 👈 关键方法
            if isempty(obj.elements)
                error('Queue is empty');
            end
            pos = obj.elements(1).pos;      % 正确访问字段
            fscore = obj.elements(1).fscore;
            obj.elements(1) = [];          % 移除队首元素
        end
        
        function tf = isEmpty(obj)
            tf = isempty(obj.elements);
        end
        
        % 可选：添加调试方法检查元素
        function showElements(obj)
            for i = 1:length(obj.elements)
                fprintf('元素%d: pos=[%d,%d], fscore=%.1f\n', ...
                        i, obj.elements(i).pos(1), obj.elements(i).pos(2), obj.elements(i).fscore);
            end
        end
        
        function tf = containsPos(obj, pos)
            % 检查队列中是否存在指定坐标的节点
            tf = false;
            pos = reshape(pos, 1, 2);  % 规范输入格式
            for i = 1:length(obj.elements)
                if isequal(obj.elements(i).pos, pos)
                    tf = true;
                    return;
                end
            end
        end
    end
end

