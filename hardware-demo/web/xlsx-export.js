// Dependency-free Excel workbook exporter. ZIP entries are stored (no compression).
(function(){
'use strict';
const encoder=new TextEncoder();
const xml=s=>String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;').replace(/'/g,'&apos;');
const col=n=>{let s='';for(n++;n;n=Math.floor((n-1)/26))s=String.fromCharCode(65+(n-1)%26)+s;return s;};
const u16=(v,n)=>{v[n]=v[n]||0;};
function zip(entries){
  const chunks=[],directory=[];let offset=0;
  const crcTable=Array.from({length:256},(_,n)=>{for(let i=0;i<8;i++)n=n&1?0xedb88320^(n>>>1):n>>>1;return n>>>0;});
  const crc32=data=>{let c=0xffffffff;for(const b of data)c=crcTable[(c^b)&255]^(c>>>8);return(c^0xffffffff)>>>0;};
  const put=(dv,off,val,size)=>size===2?dv.setUint16(off,val,true):dv.setUint32(off,val,true);
  for(const [name,body] of entries){
    const filename=encoder.encode(name),bytes=encoder.encode(body),crc=crc32(bytes);
    const local=new Uint8Array(30+filename.length),v=new DataView(local.buffer);
    put(v,0,0x04034b50,4);put(v,4,20,2);put(v,6,0x800,2);put(v,14,crc,4);
    put(v,18,bytes.length,4);put(v,22,bytes.length,4);put(v,26,filename.length,2);local.set(filename,30);
    chunks.push(local,bytes);
    const central=new Uint8Array(46+filename.length),d=new DataView(central.buffer);
    put(d,0,0x02014b50,4);put(d,4,20,2);put(d,6,20,2);put(d,8,0x800,2);
    put(d,16,crc,4);put(d,20,bytes.length,4);put(d,24,bytes.length,4);
    put(d,28,filename.length,2);put(d,42,offset,4);central.set(filename,46);
    directory.push(central);offset+=local.length+bytes.length;
  }
  const centralSize=directory.reduce((n,c)=>n+c.length,0),end=new Uint8Array(22),v=new DataView(end.buffer);
  put(v,0,0x06054b50,4);put(v,8,entries.length,2);put(v,10,entries.length,2);
  put(v,12,centralSize,4);put(v,16,offset,4);
  return new Blob([...chunks,...directory,end],{type:'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet'});
}
window.exportRoverXlsx=(headers,rows,filename)=>{
  const cols=headers.length,last=col(cols-1),widths=headers.map(h=>Math.min(52,Math.max(13,h.length+3)));
  const cell=(value,ref,header)=>{
    if(value===null||value===undefined||value==='')return '';
    const style=header?' s="1"':'';
    if(!header&&typeof value==='number'&&Number.isFinite(value))return '<c r="'+ref+'"><v>'+value+'</v></c>';
    if(!header&&typeof value==='string'&&value.trim()!==''&&Number.isFinite(Number(value))&&value.trim().length<24)
      return '<c r="'+ref+'"><v>'+Number(value)+'</v></c>';
    return '<c r="'+ref+'" t="inlineStr"'+style+'><is><t>'+xml(value)+'</t></is></c>';
  };
  const rowXml=(values,index)=>'<row r="'+index+'">'+values.map((v,j)=>cell(v,col(j)+index,index===1)).join('')+'</row>';
  const sheet='<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'+
    '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'+
    '<dimension ref="A1:'+last+(rows.length+1)+'"/><sheetViews><sheetView workbookViewId="0">'+
    '<pane ySplit="1" topLeftCell="A2" activePane="bottomLeft" state="frozen"/></sheetView></sheetViews>'+
    '<sheetFormatPr defaultRowHeight="15"/><cols>'+widths.map((w,i)=>'<col min="'+(i+1)+'" max="'+(i+1)+'" width="'+w+'" customWidth="1"/>').join('')+
    '</cols><sheetData>'+rowXml(headers,1)+rows.map((r,i)=>rowXml(r,i+2)).join('')+
    '</sheetData><autoFilter ref="A1:'+last+(rows.length+1)+'"/></worksheet>';
  const files=[
    ['[Content_Types].xml','<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/></Types>'],
    ['_rels/.rels','<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/></Relationships>'],
    ['xl/workbook.xml','<?xml version="1.0" encoding="UTF-8"?><workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"><sheets><sheet name="Telemetry" sheetId="1" r:id="rId1"/></sheets></workbook>'],
    ['xl/_rels/workbook.xml.rels','<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/><Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" Target="styles.xml"/></Relationships>'],
    ['xl/styles.xml','<?xml version="1.0" encoding="UTF-8"?><styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"><fonts count="2"><font><sz val="11"/><name val="Calibri"/></font><font><b/><sz val="11"/><name val="Calibri"/></font></fonts><fills count="2"><fill><patternFill patternType="none"/></fill><fill><patternFill patternType="gray125"/></fill></fills><borders count="1"><border/></borders><cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs><cellXfs count="2"><xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/><xf numFmtId="0" fontId="1" fillId="0" borderId="0" xfId="0" applyFont="1"/></cellXfs></styleSheet>'],
    ['xl/worksheets/sheet1.xml',sheet]
  ];
  const blob=zip(files),url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download=filename;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
};
})();
