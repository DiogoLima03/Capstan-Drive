function txt = decode_ecat_status(v)
%DECODE_ECAT_STATUS Explain the ecat_status value returned by ecat_init.
%   txt = decode_ecat_status(v)   or, after a run:
%   r = Simulink.sdi.Run.getLatest; s = r.getSignalsByName('ecat_status_raw'); decode_ecat_status(s.Values.Data(end))
v = double(v);
if v >= 1
    txt = sprintf('OK: %d slave(s) in OP, drive ready to switch on', v); return
end
fixed = {
    -1,  'ec_init failed (unknown reason)'
    -11, 'Ethernet: HAL_ETH_Init failed'
    -12, 'Ethernet: no link (cable, PHY, drive off)'
    -13, 'Ethernet: HAL_ETH_Start failed'
    -21, 'No slaves: no frame could be sent'
    -22, 'No slaves: frames sent, nothing came back (cable, drive EtherCAT port)'
    -23, 'No slaves: frames came back, but no slave processed them'
    -24, 'No slaves: MAC sent no good frames (TX pins)'
    -25, 'No slaves: frames came back with CRC errors (RX pins)'
    -26, 'No slaves: frames came back but the Rx DMA dropped them'
    -27, 'No slaves: an Ethernet pin is not in Ethernet (AF11) mode'
    -3,  'Slave 1 is not a C5-E (vendor 0x26C / product 0x4E)'
    -4,  'PDO-mapping SDO write refused by the drive'
    -5,  'Drive did not reach SAFE-OP'
    -6,  'Process data size smaller than expected'
    -7,  'Drive did not reach OP'
    };
k = find([fixed{:,1}] == v, 1);
if ~isempty(k), txt = fixed{k,2}; return, end

if v <= -1000000                               % -(1000000 + errnum*100000 + code)
    r = -v - 1000000;
    errnum = floor(r / 100000);
    code   = mod(r, 100000);
    txt = sprintf('OP reached, drive not ready: error %d, %s (code 0x%04X)', ...
        errnum, c5e_error_text(errnum), code);
elseif v <= -1000                              % -(state*1000 + AL status code)
    st = floor(-v / 1000);  al = mod(-v, 1000);
    txt = sprintf('OP refused: drive in %s, AL status 0x%04X (%s)', ...
        al_state_text(st), al, al_code_text(al));
else
    txt = sprintf('Unknown code %d', v);
end
end

function t = c5e_error_text(n)   % C5-E manual v1.6.0, 1003h error number
tbl = containers.Map('KeyType','double','ValueType','char');
tbl(0)='watchdog reset'; tbl(1)='input voltage too high'; tbl(2)='output current too high';
tbl(3)='input voltage too low'; tbl(4)='error at fieldbus'; tbl(7)='sensor 1 fault';
tbl(8)='sensor 2 fault'; tbl(9)='sensor 3 fault'; tbl(12)='overtemperature';
tbl(13)='following error'; tbl(15)='motor blocked'; tbl(22)='rated current not set (203Bh:01)';
tbl(23)='encoder resolution / pole pairs incorrect'; tbl(24)='motor current too high, adjust PI parameters';
tbl(25)='internal software error'; tbl(30)='speed monitoring: slippage too large';
tbl(46)='interlock (60FDh bit 3 = 0)';
if isKey(tbl, n), t = tbl(n); else, t = 'see C5-E manual 1003h'; end
end

function t = al_state_text(st)
names = {1,'INIT'; 2,'PRE-OP'; 3,'BOOT'; 4,'SAFE-OP'; 8,'OP'};
base = bitand(st, 15);  k = find([names{:,1}] == base, 1);
if isempty(k), t = sprintf('state %d', st); else, t = names{k,2}; end
if bitand(st, 16), t = [t ' + ERROR']; end
end

function t = al_code_text(al)
codes = {0,'no error'; 17,'invalid requested state change'; 27,'sync manager watchdog'; ...
    29,'invalid output configuration'; 30,'invalid input configuration'; ...
    36,'invalid input mapping'; 37,'invalid output mapping'; 45,'invalid DC sync configuration'};
k = find([codes{:,1}] == al, 1);
if isempty(k), t = 'see ETG.1020 AL status codes'; else, t = codes{k,2}; end
end