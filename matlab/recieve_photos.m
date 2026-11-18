function receive_photos(port, baud, outDir, analyzer)
%RECEIVE_PHOTOS Receive raw grayscale photos from the ESP32-CAM over serial.
%   Rebuilds each image from its pixel values (0-255), saves it as a PNG
%   (lossless) and shows it in a figure window. The latest photo is also
%   put in the workspace as 'lastPhoto' (an H x W uint8 array).
%
%   receive_photos("/dev/cu.usbserial-310")
%   receive_photos("/dev/cu.usbserial-310", 115200, "~/Desktop/captures")
%
%   Expected framing from the ESP32:
%       IMG_START <filename> <width> <height>\n
%       <width*height bytes, row by row from the top-left>
%       \nIMG_END\n
%
%   After each photo is saved, the bus-photo-analyzer Claude skill is run on
%   it in the background (analyze_capture.sh). When its result file
%   <photo>.json appears, the codes are sent back to the ESP32 on the same
%   serial port as one line:
%       <1,2>\n   (0 none, 1 person, 2 wheelchair, 3 bike, 5 retake, E error)
%
%   Close the Arduino Serial Monitor first. Press Ctrl+C to stop.
%   Requires MATLAB R2019b or newer (serialport).

arguments
    port   (1,1) string
    baud   (1,1) double = 115200
    outDir (1,1) string = fullfile(pwd, "/Documents/MATLAB/captures")
    analyzer (1,1) string = fullfile(getenv("HOME"), ".claude", "skills", ...
        "bus-photo-analyzer", "analyze_capture.sh")
end

resultTimeout = 120;   % seconds to wait for Claude before sending <E>

if startsWith(outDir, "~")
    outDir = fullfile(getenv("HOME"), extractAfter(outDir, 1));
end
if ~isfolder(outDir)
    mkdir(outDir);
end

s = serialport(port, baud, "Timeout", 5);
cleanup = onCleanup(@() delete(s));   % closes the port on Ctrl+C or error

% Keep DTR/RTS low so the ESP32 isn't held in reset / boot mode
setDTR(s, false);
setRTS(s, false);
flush(s);

fprintf("Listening on %s at %d baud.\n", port, baud);
fprintf("Saving photos to: %s\n", outDir);
fprintf("Analyzer: %s\n", analyzer);
fprintf("Press Ctrl+C to stop.\n\n");

buf = zeros(1, 0, "uint8");  % received bytes not yet processed
pending = false;             % true while collecting a photo's pixels
name = ""; w = 0; h = 0; sz = 0;
lastLen = 0; tWait = tic; lastPct = -1;
fig = [];
jobs = struct("png", {}, "json", {}, "t0", {});   % photos awaiting a result

while true
    % Read whatever has arrived as raw bytes
    n = s.NumBytesAvailable;
    if n > 0
        buf = [buf, uint8(read(s, n, "uint8"))]; %#ok<AGROW>
    else
        pause(0.01);
    end

    % Send any finished analysis results back to the ESP32
    if ~isempty(jobs)
        jobs = sendResults(s, jobs, resultTimeout);
    end

    % ---- Looking for the next photo header ----
    if ~pending
        txt = char(buf);
        hdr = strfind(txt, 'IMG_START ');

        if isempty(hdr)
            % Print complete text lines, keep any partial line for later
            lastLF = find(buf == 10, 1, "last");
            if ~isempty(lastLF)
                printLog(txt(1:lastLF));
                buf = buf(lastLF+1:end);
            elseif numel(buf) > 10000
                buf = zeros(1, 0, "uint8");  % junk with no newline
            end
            continue;
        end

        hdr = hdr(1);
        lf = find(buf(hdr:end) == 10, 1);
        if isempty(lf)
            continue;  % header line not complete yet
        end
        lf = lf + hdr - 1;

        printLog(txt(1:hdr-1));
        tok = regexp(txt(hdr:lf), 'IMG_START (\S+) (\d+) (\d+)', 'tokens', 'once');
        buf = buf(lf+1:end);

        if isempty(tok)
            fprintf("Malformed header, skipped.\n");
            continue;
        end

        name = string(tok{1});
        w = str2double(tok{2});
        h = str2double(tok{3});
        sz = w * h;
        fprintf("Receiving %s (%d x %d)... ", name, w, h);
        pending = true;
        lastLen = numel(buf);
        lastPct = -1;
        tWait = tic;
    end

    % ---- Collecting the pixel bytes ----
    if pending
        if numel(buf) >= sz
            data = buf(1:sz);
            buf = buf(sz+1:end);
            pending = false;
            [fig, fname] = saveAndShow(data, w, h, name, outDir, fig);
            if fname ~= ""
                jobs(end+1) = startAnalysis(fname, analyzer); %#ok<AGROW>
            end
        elseif numel(buf) > lastLen
            lastLen = numel(buf);
            tWait = tic;
            pct = floor(100 * lastLen / sz / 25) * 25;   % progress every 25%
            if pct > lastPct && pct > 0
                fprintf("%d%% ", pct);
                lastPct = pct;
            end
        elseif toc(tWait) > 5
            fprintf("stalled at %d of %d bytes, photo discarded.\n", numel(buf), sz);
            buf = zeros(1, 0, "uint8");
            pending = false;
        end
    end
end
end

% ------------------------------------------------------------------------
function printLog(txt)
% Print ESP32 debug text, skipping blank lines and the IMG_END marker
lines = splitlines(string(txt));
for i = 1:numel(lines)
    c = char(strtrim(lines(i)));
    c(c < 32 | c > 126) = [];   % drop non-printable junk (e.g. boot noise)
    if ~isempty(c) && ~strcmp(c, 'IMG_END')
        fprintf("[ESP32] %s\n", c);
    end
end
end

% ------------------------------------------------------------------------
function [fig, fname] = saveAndShow(data, w, h, name, outDir, fig)
% Pixels arrive row by row; MATLAB fills column by column, so transpose
img = reshape(data, [w, h]).';

stamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
[~, base] = fileparts(name);
fname = fullfile(outDir, stamp + "_" + base + ".png");

try
    imwrite(img, fname);
    fprintf("saved to %s\n", fname);
catch err
    fprintf("\nERROR saving %s: %s\n", fname, err.message);
    fname = "";
end

assignin("base", "lastPhoto", img);   % latest photo in the workspace

if isempty(fig) || ~isvalid(fig)
    fig = figure("Name", "ESP32-CAM");
end
figure(fig);
image(img);
colormap(gray(256));
axis image off;
title(stamp + "  " + base, "Interpreter", "none");
drawnow;
end

% ------------------------------------------------------------------------
function job = startAnalysis(fname, analyzer)
% Run the Claude skill on the photo in the background; it writes <photo>.json
[folder, base] = fileparts(fname);
job.png  = fname;
job.json = fullfile(folder, base + ".json");
job.t0   = tic;
if isfile(job.json)
    delete(job.json);   % don't pick up a stale result
end
cmd = sprintf('"%s" "%s" > /dev/null 2>&1 &', analyzer, fname);
system(cmd);
fprintf("Analyzing %s ...\n", base);
end

% ------------------------------------------------------------------------
function jobs = sendResults(s, jobs, timeoutSec)
% Send "<codes>\n" to the ESP32 for every photo whose result is ready
done = false(size(jobs));
for i = 1:numel(jobs)
    msg = "";
    if isfile(jobs(i).json)
        try
            r = jsondecode(fileread(jobs(i).json));
            codes = r.codes;
        catch
            codes = [];
        end
        if isempty(codes)
            msg = "<E>";
        else
            msg = "<" + strjoin(string(codes(:).'), ",") + ">";
        end
    elseif toc(jobs(i).t0) > timeoutSec
        msg = "<E>";
        fprintf("Analysis timed out for %s\n", jobs(i).png);
    end

    if msg ~= ""
        write(s, uint8(char(msg + newline)), "uint8");
        [~, base] = fileparts(jobs(i).png);
        fprintf("Result %s -> sent %s to ESP32\n", base, msg);
        done(i) = true;
    end
end
jobs(done) = [];
end
