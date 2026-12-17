function hex=CBF_ARPI_FILE_HASH(filename)
% Byte-exact SHA-256. Build/preflight only.
fid=fopen(filename,'rb');assert(fid>=0,'CBFRPI:MissingFile','%s',filename);
c=onCleanup(@()fclose(fid));md=java.security.MessageDigest.getInstance('SHA-256');
while true
 b=fread(fid,65536,'*uint8');if isempty(b),break;end
 md.update(typecast(b(:),'int8'));
end
hex=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
