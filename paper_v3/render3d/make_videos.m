function make_videos(frameRoot, repoRoot)
%MAKE_VIDEOS Encode the path-traced rig frames into the website videos.
%   make_videos(frameRoot, repoRoot) reads frameRoot/frames_afc/f####.png and
%   frameRoot/frames_afc_aw/f####.png (written by rig_anim.py) and writes
%     cad/rig_bump_afc.mp4, cad/rig_bump_afc_aw.mp4   single rigs, 1280x720
%     cad/rig_bump_compare.mp4                        side by side, 1920x540
%     media/rig_bump_*.jpg                            poster frames
%     media/rig_bump_compare.gif                      README preview
ctrl = {'afc', 'afc_aw'};
F = cell(1, 2);
for c = 1:2
    d = dir(fullfile(frameRoot, ['frames_' ctrl{c}], 'f*.png'));
    [~, order] = sort({d.name});
    d = d(order);
    F{c} = cell(1, numel(d));
    for k = 1:numel(d)
        F{c}{k} = imread(fullfile(d(k).folder, d(k).name));
    end
    fprintf('%s: %d frames\n', ctrl{c}, numel(d));
end
n = min(numel(F{1}), numel(F{2}));
posterFrame = 95;   % t = 1.88 s: largest body difference (AFC wheel off the road)

for c = 1:2
    out = fullfile(repoRoot, 'cad', ['rig_bump_' ctrl{c} '.mp4']);
    writeVideo_(out, F{c}(1:n));
    imwrite(imresize(F{c}{posterFrame}, [360 640]), ...
        fullfile(repoRoot, 'media', ['rig_bump_' ctrl{c} '.jpg']), 'Quality', 88);
end

% side by side, with a thin divider
C = cell(1, n);
for k = 1:n
    a = imresize(F{1}{k}, [540 960]);
    b = imresize(F{2}{k}, [540 960]);
    a(:, end-1:end, :) = 255; b(:, 1:2, :) = 255;
    C{k} = [a, b];
end
writeVideo_(fullfile(repoRoot, 'cad', 'rig_bump_compare.mp4'), C);
imwrite(C{posterFrame}, fullfile(repoRoot, 'media', 'rig_bump_compare.jpg'), 'Quality', 88);

% README gif: every third frame, 720 px wide, 64-colour shared map (~1.4 MB)
gifPath = fullfile(repoRoot, 'media', 'rig_bump_compare.gif');
idx = 1:3:n;
small = cellfun(@(x) imresize(x, [203 720]), C(idx), 'UniformOutput', false);
[~, map] = rgb2ind(cat(1, small{1:8:end}), 64, 'nodither');
for j = 1:numel(small)
    X = rgb2ind(small{j}, map, 'nodither');
    if j == 1
        imwrite(X, map, gifPath, 'gif', 'LoopCount', Inf, 'DelayTime', 0.12);
    else
        imwrite(X, map, gifPath, 'gif', 'WriteMode', 'append', 'DelayTime', 0.12);
    end
end
fprintf('videos written\n');
end

function writeVideo_(path, frames)
v = VideoWriter(path, 'MPEG-4');
v.FrameRate = 25;
v.Quality = 92;
open(v);
for k = 1:numel(frames)
    writeVideo(v, frames{k});
end
close(v);
fprintf('%s\n', path);
end
