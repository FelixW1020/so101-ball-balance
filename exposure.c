// The wrist camera's shutter over USB, which macOS and OpenCV do not offer. exposure -> mode, exposure in .1 ms, gain. exposure MODE [EXPOSURE GAIN]: sets first; mode 8 = automatic, 1 = fixed
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <IOKit/IOCFPlugIn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static IOUSBDeviceInterface **d; static int VC=0;
static int rq(int type,int req,int sel,int unit,void*b,int n){ IOUSBDevRequest r={type,req,sel<<8,(unit<<8)|VC,n,b,0}; return (*d)->DeviceRequest(d,&r); }
int main(int a,char**v){ CFMutableDictionaryRef m=IOServiceMatching("IOUSBHostDevice"); int vid=1443,pid=37424; CFDictionarySetValue(m,CFSTR("idVendor"),CFNumberCreate(0,kCFNumberIntType,&vid)); CFDictionarySetValue(m,CFSTR("idProduct"),CFNumberCreate(0,kCFNumberIntType,&pid));
 io_service_t s=IOServiceGetMatchingService(0,m); if(!s){puts("camera not found");return 1;} IOCFPlugInInterface**p; SInt32 sc; int k=IOCreatePlugInInterfaceForService(s,kIOUSBDeviceUserClientTypeID,kIOCFPlugInInterfaceID,&p,&sc); if(k){printf("no access %x\n",k);return 1;} (*p)->QueryInterface(p,CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID),(LPVOID*)&d);
 IOUSBConfigurationDescriptorPtr c; k=(*d)->GetConfigurationDescriptorPtr(d,0,&c); if(k){printf("no descriptor %x\n",k);return 1;} int ct=0,pu=0,sub=0,cls=0; unsigned char*b=(unsigned char*)c; int L=c->wTotalLength;
 for(int i=0;i<L&&b[i];i+=b[i]){ if(b[i+1]==4){cls=b[i+5];sub=b[i+6]; if(cls==14&&sub==1)VC=b[i+2];} if(b[i+1]==0x24&&cls==14&&sub==1){ if(b[i+2]==2&&(b[i+4]|b[i+5]<<8)==0x201){ct=b[i+3];} if(b[i+2]==5){pu=b[i+3];} } }
 if(!ct||!pu){puts("no shutter to set");return 1;}
 if(a>1){ int x=atoi(v[1]); k=rq(0x21,1,2,ct,&x,1); if(!k&&a>2){ x=atoi(v[2]); k=rq(0x21,1,4,ct,&x,4); } if(!k&&a>3){ x=atoi(v[3]); k=rq(0x21,1,4,pu,&x,2); } if(k){printf("refused %x\n",k);return 1;} }
 int m_=0,e=0,g=0; if(rq(0xA1,0x81,2,ct,&m_,1)||rq(0xA1,0x81,4,ct,&e,4)||rq(0xA1,0x81,4,pu,&g,2)){puts("no answer");return 1;} printf("%d %d %d\n",m_,e,g); return 0; }
