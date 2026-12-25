function hash=ROMCBF_FILE_HASH(p)
fid=fopen(p,'rb');assert(fid>=0,'ファイルが見つかりません: %s',p);
closeFile=onCleanup(@()fclose(fid)); %#ok<NASGU>
b=fread(fid,inf,'*uint8');md=java.security.MessageDigest.getInstance('SHA-256');
md.update(typecast(b(:),'int8'));v=typecast(md.digest(),'uint8');
hash=lower(reshape(dec2hex(v,2).',1,[]));
end
