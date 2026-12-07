#include <libobsensor/ObSensor.hpp>
#include <libobsensor/hpp/Utils.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/freetype.hpp>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include <cstdlib>
#include <cmath>
#include <vector>

using Clock=std::chrono::steady_clock;
double now(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
std::atomic<bool> running{true};
const std::string serials[2]={"AY44C3300NN","AY4J53100HG"};
struct State {cv::Mat image; uint64_t count=0; double last=0, fps=0; float scale=1; std::string error="Starting";};
State states[4]; std::mutex mutexes[4];
int rw=640,rh=480,dw=640,dh=480,dfps=30;
bool enableYolo=std::getenv("MANGO_YOLO26")!=nullptr;
bool enable3D=std::getenv("MANGO_TARGET3D")!=nullptr;
bool frontCapture=std::getenv("MANGO_PICK_FRONT")!=nullptr;
bool dualCapture=!frontCapture && std::getenv("MANGO_PICK_DUAL")!=nullptr;
bool pickCapture=frontCapture||dualCapture;
cv::Ptr<cv::freetype::FreeType2> chineseFont;
void update(int i,cv::Mat image,float scale=1){
    static double begins[4]={now(),now(),now(),now()}; static int counts[4]={0,0,0,0};
    double t=now(); std::lock_guard<std::mutex> lock(mutexes[i]);
    auto &s=states[i]; s.image=std::move(image);s.scale=scale;s.last=t;s.count++;s.error="";
    if(++counts[i] && t-begins[i]>=1){s.fps=counts[i]/(t-begins[i]);counts[i]=0;begins[i]=t;}
}
void rgb(int i){
    std::string path="/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Orbbec_Gemini_E_RGB_Camera_"+serials[i]+"-video-index0";
    while(running){
        cv::VideoCapture cap(path,cv::CAP_V4L2);
        cap.set(cv::CAP_PROP_FOURCC,cv::VideoWriter::fourcc('M','J','P','G'));
        cap.set(cv::CAP_PROP_FRAME_WIDTH,rw);cap.set(cv::CAP_PROP_FRAME_HEIGHT,enable3D?360:rh);
        cap.set(cv::CAP_PROP_FPS,30);cap.set(cv::CAP_PROP_BUFFERSIZE,4);
        // The picking camera meters the scene before RGB is shared with inference and preview.
        // Keep its requested frame period fixed when lighting changes.
        int fd=open(path.c_str(),O_RDWR);
        if(fd>=0){
            auto setControl=[&](unsigned id,int value){
                v4l2_control control{};control.id=id;control.value=value;
                if(ioctl(fd,VIDIOC_S_CTRL,&control)<0)
                    std::cerr<<"Camera control failed for "<<serials[i]<<": "<<id<<std::endl;
            };
            setControl(V4L2_CID_EXPOSURE_AUTO,frontCapture?V4L2_EXPOSURE_APERTURE_PRIORITY:V4L2_EXPOSURE_MANUAL);
            if(!frontCapture)setControl(V4L2_CID_EXPOSURE_ABSOLUTE,dualCapture?300:100);
            setControl(V4L2_CID_EXPOSURE_AUTO_PRIORITY,0);
            close(fd);
        }
        uint64_t seq=0;
        while(running && cap.isOpened()) {
            cv::Mat f;if(!cap.read(f))break;
            double rgbStamp=now();
            if(pickCapture){
                const double kernelStamp=cap.get(cv::CAP_PROP_POS_MSEC)*.001;
                if(kernelStamp>0 && std::abs(kernelStamp-rgbStamp)<2.)rgbStamp=kernelStamp;
            }
            if(enable3D){if(f.cols!=640||f.rows!=360){std::lock_guard<std::mutex> l(mutexes[i]);states[i].error="Calibrated RGB mode 640x360 unavailable";break;}cv::copyMakeBorder(f,f,60,60,0,0,cv::BORDER_CONSTANT);}
            update(i,f);
            if(enableYolo){
                std::string path="/dev/shm/mango_yolo26_rgb"+std::to_string(i)+".bin";
                std::ofstream out(path+".tmp",std::ios::binary);double ts=rgbStamp;uint32_t w=f.cols,h=f.rows;++seq;
                out.write((char*)&seq,8);out.write((char*)&ts,8);out.write((char*)&w,4);out.write((char*)&h,4);
                out.write((char*)f.data,f.total()*f.elemSize());out.close();rename((path+".tmp").c_str(),path.c_str());
            }
        }
        cap.release();if(running)std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}
void depth(int i,std::shared_ptr<ob::Device> dev){
    try{
        ob::Pipeline pipe(dev);auto profiles=pipe.getStreamProfileList(OB_SENSOR_DEPTH);
        auto profile=profiles->getVideoStreamProfile(dw,dh,OB_FORMAT_Y11,dfps);
        auto config=std::make_shared<ob::Config>();config->enableStream(profile);pipe.start(config);
        dev->setBoolProperty(OB_PROP_LASER_BOOL,true);
        // Same low-fruit surface detail setting used by the tested PC console.
        struct FilterRestore {
            std::shared_ptr<ob::Device> device;
            bool changed;
            ~FilterRestore() {
                if(changed)try {device->setBoolProperty(OB_PROP_DEPTH_SOFT_FILTER_BOOL,true);}
                catch(const ob::Error &e){std::cerr<<e.getMessage()<<std::endl;}
            }
        } restore{dev,false};
        if(pickCapture && dev->isPropertySupported(OB_PROP_DEPTH_SOFT_FILTER_BOOL,OB_PERMISSION_READ_WRITE)
                && dev->getBoolProperty(OB_PROP_DEPTH_SOFT_FILTER_BOOL)){
            restore.changed=true;
            dev->setBoolProperty(OB_PROP_DEPTH_SOFT_FILTER_BOOL,false);
        }
        std::cout<<"DEPTH "<<serials[i]<<" laser="<<dev->getBoolProperty(OB_PROP_LASER_BOOL)<<" LDP="<<dev->getBoolProperty(OB_PROP_LDP_BOOL)<<std::endl;
        // Match factory calibration exactly; do not guess intrinsics for another aspect ratio.
        OBCameraParam params{};auto calibrations=dev->getCalibrationCameraParamList();
        for(unsigned k=0;k<calibrations->count();k++){auto candidate=calibrations->getCameraParam(k);
            if(candidate.depthIntrinsic.width==dw && candidate.depthIntrinsic.height==dh && candidate.rgbIntrinsic.width==640 && candidate.rgbIntrinsic.height==360){params=candidate;break;}}
        if(params.depthIntrinsic.fx<=0||params.rgbIntrinsic.fx<=0)throw std::runtime_error("No matching factory calibration");
        // Native color is 640x360, centered in a 640x480 canvas.
        params.rgbIntrinsic.cy+=60;params.rgbIntrinsic.height=480;
        auto kd=params.depthIntrinsic;auto kc=params.rgbIntrinsic;
        cv::Mat K=(cv::Mat_<double>(3,3)<<kd.fx,0,kd.cx,0,kd.fy,kd.cy,0,0,1);
        auto dd=params.depthDistortion;
        cv::Mat D=(cv::Mat_<double>(1,8)<<dd.k1,dd.k2,dd.p1,dd.p2,dd.k3,dd.k4,dd.k5,dd.k6);
        std::vector<cv::Point2f> pixels,rays;
        for(int v=0;v<dh;v++)for(int u=0;u<dw;u++)pixels.emplace_back(u,v);
        cv::undistortPoints(pixels,rays,K,D);
        std::vector<cv::Point3f> transformedRays;auto &r=params.transform.rot;
        for(auto ray:rays)transformedRays.emplace_back(r[0]*ray.x+r[1]*ray.y+r[2],r[3]*ray.x+r[4]*ray.y+r[5],r[6]*ray.x+r[7]*ray.y+r[8]);
        std::ofstream cal("calibration_"+serials[i]+".json");
        cal<<std::setprecision(10)<<"{\"color_mode\":\"native 640x360 padded top/bottom 60 to 640x480\",\"serial\":\""<<serials[i]<<"\",\"is_mirrored\":"<<(params.isMirrored?"true":"false");
        auto intrinsic=[&](const char* name,OBCameraIntrinsic p){cal<<",\""<<name<<"\":{\"fx\":"<<p.fx<<",\"fy\":"<<p.fy<<",\"cx\":"<<p.cx<<",\"cy\":"<<p.cy<<",\"width\":"<<p.width<<",\"height\":"<<p.height<<"}";};
        intrinsic("depth_intrinsic",params.depthIntrinsic);intrinsic("rgb_intrinsic",params.rgbIntrinsic);
        auto distortion=[&](const char* name,OBCameraDistortion p){cal<<",\""<<name<<"\":["<<p.k1<<","<<p.k2<<","<<p.p1<<","<<p.p2<<","<<p.k3<<","<<p.k4<<","<<p.k5<<","<<p.k6<<"]";};
        distortion("depth_distortion",params.depthDistortion);distortion("rgb_distortion",params.rgbDistortion);
        cal<<",\"d2c_rotation\":[";for(int k=0;k<9;k++){if(k)cal<<",";cal<<params.transform.rot[k];}
        cal<<"],\"d2c_translation_mm\":[";for(int k=0;k<3;k++){if(k)cal<<",";cal<<params.transform.trans[k];}cal<<"]}\n";cal.close();
        uint64_t seq=0;
        while(running){
            auto frames=pipe.waitForFrames(200);if(!frames)continue;
            auto f=frames->depthFrame();if(!f)continue;
            if(f->dataSize()<f->width()*f->height()*2)throw std::runtime_error("Depth frame is not unpacked uint16");
            double ts=now();
            if(pickCapture){
                const double epoch=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
                const double systemStamp=f->systemTimeStampUs()*.000001;
                if(systemStamp>1000000000.)ts-=epoch-systemStamp;
            }
            if(enable3D){
                cv::Mat raw=cv::Mat::zeros(480,640,CV_16UC1);
                const auto *values=static_cast<const uint16_t*>(f->data());auto dc=params.rgbDistortion;auto &tr=params.transform.trans;const float unit=f->getValueScale();
                for(size_t k=0;k<transformedRays.size();k++){
                    float z=values[k]*unit;if(z<=0)continue;
                    auto ray=transformedRays[k];float X=z*ray.x+tr[0],Y=z*ray.y+tr[1],Z=z*ray.z+tr[2];if(Z<=0||Z>65535)continue;
                    float x=X/Z,y=Y/Z,r2=x*x+y*y,r4=r2*r2,r6=r4*r2;
                    float radial=(1+dc.k1*r2+dc.k2*r4+dc.k3*r6)/(1+dc.k4*r2+dc.k5*r4+dc.k6*r6);
                    float xp=x*radial+2*dc.p1*x*y+dc.p2*(r2+2*x*x);
                    float yp=y*radial+dc.p1*(r2+2*y*y)+2*dc.p2*x*y;
                    float uf=kc.fx*xp+kc.cx,vf=kc.fy*yp+kc.cy;
                    if(!std::isfinite(uf)||!std::isfinite(vf)||uf<0||uf>=639.5f||vf<59.5f||vf>=419.5f)continue;
                    int u=int(uf+.5f),v=int(vf+.5f);
                    if(u<0||u>=640||v<60||v>=420)continue;
                    auto &dst=raw.at<uint16_t>(v,u);uint16_t mm=uint16_t(Z+.5f);if(dst==0||mm<dst)dst=mm;
                }
                update(i+2,raw,1);
                std::string path="/dev/shm/mango_yolo26_depth"+std::to_string(i)+".bin";
                std::ofstream out(path+".tmp",std::ios::binary);uint32_t w=raw.cols,h=raw.rows;float scale=1;++seq;
                out.write((char*)&seq,8);out.write((char*)&ts,8);out.write((char*)&w,4);out.write((char*)&h,4);out.write((char*)&scale,4);
                out.write((char*)raw.data,raw.total()*raw.elemSize());out.close();rename((path+".tmp").c_str(),path.c_str());
            }else {cv::Mat raw(f->height(),f->width(),CV_16UC1,f->data());update(i+2,raw.clone(),f->getValueScale());}
        }
        pipe.stop();
    }catch(const ob::Error &e){std::lock_guard<std::mutex> l(mutexes[i+2]);states[i+2].error=e.getMessage();std::cerr<<serials[i]<<": "<<e.getMessage()<<std::endl;}
    catch(const std::exception &e){std::cerr<<e.what()<<std::endl;}
}
double cpu(){
    static unsigned long long prevTotal=0,prevIdle=0;
    std::ifstream f("/proc/stat");std::string label;unsigned long long u,n,s,idle,io,irq,soft,steal;
    f>>label>>u>>n>>s>>idle>>io>>irq>>soft>>steal;
    auto total=u+n+s+idle+io+irq+soft+steal, rest=idle+io;
    double value=prevTotal && total>prevTotal ? 100.*(1.-double(rest-prevIdle)/(total-prevTotal)):0;
    prevTotal=total;prevIdle=rest;return value;
}
double temp(){double v=0;std::ifstream("/sys/class/thermal/thermal_zone0/temp")>>v;return v/1000;}
double memory(){std::ifstream f("/proc/meminfo");std::string k,unit;double v,total=0,avail=0;while(f>>k>>v>>unit){if(k=="MemTotal:")total=v;if(k=="MemAvailable:")avail=v;}return (total-avail)/1024;}
std::string fixed(double v,int precision=1){std::ostringstream s;s<<std::fixed<<std::setprecision(precision)<<v;return s.str();}
void text(cv::Mat &im,std::string s,int x,int y,cv::Scalar c={100,240,140},double scale=.58){cv::putText(im,s,{x,y},cv::FONT_HERSHEY_SIMPLEX,scale,c,1,cv::LINE_AA);}
int main(int argc,char **argv) try{
    if(argc>=3){rw=std::stoi(argv[1]);rh=std::stoi(argv[2]);}
    if(argc>=6){dw=std::stoi(argv[3]);dh=std::stoi(argv[4]);dfps=std::stoi(argv[5]);}
    if(pickCapture){enableYolo=true; enable3D=true;}
    int lockfd=open("rgbd.lock",O_CREAT|O_RDWR,0600);if(flock(lockfd,LOCK_EX|LOCK_NB))return 2;
    signal(SIGINT,[](int){running=false;});signal(SIGTERM,[](int){running=false;});
    cv::setNumThreads(2);ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_ERROR);
    if(!pickCapture){
        chineseFont=cv::freetype::createFreeType2();
        chineseFont->loadFontData("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",0);
    }
    ob::Context ctx;auto devices=ctx.queryDeviceList();std::shared_ptr<ob::Device> dev[2];
    const int first=frontCapture?1:0;
    for(int i=first;i<2;++i)
        dev[i]=devices->getDeviceBySN(serials[i].c_str());
    if(pickCapture){
        std::atomic<bool> depthFailed{false};
        for(int i=first;i<2;++i)
            if(!dev[i])throw std::runtime_error("Missing camera "+serials[i]);
        std::vector<std::thread> workers;
        for(int i=first;i<2;++i){
            workers.emplace_back([&,i]{
                depth(i,dev[i]);
                if(running.exchange(false))depthFailed=true;
            });
            workers.emplace_back(rgb,i);
        }
        while(running){
            std::ostringstream out;out<<"{\"timestamp\":"<<std::time(nullptr)<<",\"streams\":[";
            for(int index=0;index<4;++index){
                const int camera=index%2;
                if(camera<first)continue;
                std::lock_guard<std::mutex> lock(mutexes[index]);
                const auto &s=states[index];
                out<<(index==first?"":",")<<"{\"serial\":\""<<serials[camera]<<"\",\"stream_index\":"<<camera<<",\"type\":\""
                   <<(index<2?"rgb":"depth")<<"\",\"width\":"<<s.image.cols<<",\"height\":"<<s.image.rows
                   <<",\"live\":"<<(!s.image.empty() && now()-s.last<.5?"true":"false")<<"}";
            }
            out<<"]}";
            std::ofstream("rgbd_status.json.tmp")<<out.str()<<std::endl;
            rename("rgbd_status.json.tmp","rgbd_status.json");
            if(temp()>=85){std::cerr<<"Stopped at 85 C thermal guard"<<std::endl;running=false;}
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        for(auto &worker:workers)worker.join();
        return depthFailed ? 1 : 0;
    }
    if(!dev[0]||!dev[1])throw std::runtime_error("Both configured depth cameras are required");
    std::thread workers[4]={std::thread(depth,0,dev[0]),std::thread(depth,1,dev[1]),std::thread(rgb,0),std::thread(rgb,1)};
    const std::string title="RDK X5 | Dual RGB + Depth | S: save depth | Q: exit";
    cv::namedWindow(title,cv::WINDOW_NORMAL);cv::resizeWindow(title,1440,960);cv::moveWindow(title,180,30);
    double lastReport=0,load=0,temperature=0,mem=0;cpu();
    std::ofstream history("performance.jsonl",std::ios::app);
    while(running){
        double t=now();State snap[4];for(int i=0;i<4;i++){std::lock_guard<std::mutex> l(mutexes[i]);snap[i]=states[i];}
        if(t-lastReport>=2){load=cpu();temperature=temp();mem=memory();}
        cv::Mat canvas(enableYolo?930:900,1280,CV_8UC3,cv::Scalar(18,18,18));
        double centers[2]={0,0},valid[2]={0,0};
        for(int i=0;i<4;i++){
            int x=(i%2)*640,y=(i/2)*410;auto &s=snap[i];bool live=!s.image.empty()&&t-s.last<2;
            text(canvas,"Camera "+std::to_string(i%2+1)+" "+serials[i%2]+(i<2?" RGB":" DEPTH"),x+12,y+22);
            if(!live){text(canvas,"NO LIVE FRAME: "+s.error,x+12,y+48,{40,60,255});continue;}
            text(canvas,std::to_string(s.image.cols)+"x"+std::to_string(s.image.rows)+" | "+fixed(s.fps)+" FPS",x+12,y+46);
            cv::Mat shown;
            if(i<2) {
                shown=s.image.clone();
                if(enableYolo){
                    std::ifstream detections("/dev/shm/mango_yolo26_det"+std::to_string(i)+".txt");
                    uint64_t seq;double captured,finished,ms;int count;
                    if(detections>>seq>>captured>>finished>>ms>>count && t-captured<.5 && t>=captured){
                        for(int j=0;j<count;j++){
                            int id;float score,x1,y1,x2,y2;std::string label;
                            if(!(detections>>id>>score>>x1>>y1>>x2>>y2>>label))break;
                            cv::rectangle(shown,{int(x1),int(y1)},{int(x2),int(y2)},{40,255,100},2);
                            text(shown,label+" "+fixed(score,2),int(x1),std::max(15,int(y1)-5),{40,255,100},.5);
                        }
                        text(shown,"YOLO26n "+fixed(ms)+" ms | age "+fixed((t-captured)*1000,0)+" ms",8,shown.rows-10,{80,255,255},.5);
                    }
                    if(enable3D){
                        std::ifstream target("/dev/shm/mango_target3d_"+std::to_string(i)+".txt");double updated=0;std::string line;
                        int validTarget=0;double range=0,z=0;float bx1=0,by1=0,bx2=0,by2=0;
                        bool fresh=false,parsed=false;
                        if(target>>updated){
                            std::getline(target,line);fresh=t>=updated&&t-updated<.5;
                            parsed=bool(target>>validTarget>>range>>z>>bx1>>by1>>bx2>>by2);
                        }
                        bool measured=fresh&&parsed&&validTarget&&std::isfinite(range)&&range>0;
                        cv::Scalar labelColor=measured?cv::Scalar(0,255,255):cv::Scalar(90,170,255);
                        std::string distance=measured?"目标距离（斜距）："+fixed(range,2)+" 米":"距离无效 / 未锁定人";
                        cv::rectangle(shown,{0,0},{shown.cols-1,59},{0,0,0},cv::FILLED);
                        chineseFont->putText(shown,distance,{12,37},30,labelColor,-1,cv::LINE_AA,true);
                        if(fresh)text(shown,line,12,55,{180,220,220},.40);
                        if(fresh&&parsed&&bx2>bx1&&by2>by1){
                            if(measured)cv::rectangle(shown,{int(bx1),int(by1)},{int(bx2),int(by2)},labelColor,3);
                            std::string badge=measured?"距离 "+fixed(range,2)+" 米":"距离无效";
                            int baseline=0;auto size=chineseFont->getTextSize(badge,26,-1,&baseline);
                            int left=std::max(0,std::min(int(bx1),shown.cols-size.width-16));
                            int top=std::max(62,std::min(int(by1)-38,shown.rows-42));
                            cv::rectangle(shown,{left,top},{left+size.width+16,top+35},{15,15,15},cv::FILLED);
                            chineseFont->putText(shown,badge,{left+8,top+28},26,labelColor,-1,cv::LINE_AA,true);
                        }
                    }
                }
            }
            else {
                cv::Mat mm,gray;s.image.convertTo(mm,CV_32F,s.scale);
                centers[i-2]=mm.at<float>(mm.rows/2,mm.cols/2);valid[i-2]=100.*cv::countNonZero(s.image)/s.image.total();
                mm.convertTo(gray,CV_8U,255./4000);cv::applyColorMap(gray,shown,cv::COLORMAP_TURBO);shown.setTo(cv::Scalar(),s.image==0);
                cv::drawMarker(shown,{shown.cols/2,shown.rows/2},{255,255,255},cv::MARKER_CROSS,18,1);
                text(canvas,"Center: "+(centers[i-2]>0?fixed(centers[i-2],0)+" mm":"INVALID")+" | valid "+fixed(valid[i-2])+"%",x+265,y+46,{220,220,220},.5);
            }
            double scale=std::min(640./shown.cols,350./shown.rows);cv::Mat small;cv::resize(shown,small,{},scale,scale,cv::INTER_NEAREST);
            small.copyTo(canvas(cv::Rect(x+(640-small.cols)/2,y+58,small.cols,small.rows)));
        }
        text(canvas,"CPU total: "+fixed(load)+"% | RAM used: "+fixed(mem,0)+" MB | SoC: "+fixed(temperature)+" C",15,844,{100,230,250},.7);
        text(canvas,enable3D?"Factory D2C; RGB native 640x360 + padding; X right / Y down / Z forward, meters. No robot-frame calibration.":"Depth: near-to-far color 0-4000 mm; black = invalid. RGB/depth are NOT aligned or synchronized.",15,870,{210,210,210},.53);
        text(canvas,"S saves full-resolution RGB + uint16 depth (mm). Q/Esc exits. Requested: RGB 30 FPS / Depth "+std::to_string(dfps)+" FPS",15,893,{210,210,210},.52);
        if(enableYolo){std::ifstream f("/dev/shm/mango_yolo26_summary.txt");double updated;std::string line;if(f>>updated){std::getline(f,line);if(t-updated<5)text(canvas,line,15,921,{100,240,250},.57);else text(canvas,"YOLO26 worker offline",15,921,{0,80,255});}}
        cv::imshow(title,canvas);
        if(t-lastReport>=2){
            std::ostringstream out;out<<"{\"timestamp\":"<<std::time(nullptr)<<",\"cpu_total_pct\":"<<load<<",\"ram_used_mb\":"<<mem<<",\"soc_temp_c\":"<<temperature<<",\"streams\":[";
            for(int i=0;i<4;i++){if(i)out<<",";out<<"{\"serial\":\""<<serials[i%2]<<"\",\"type\":\""<<(i<2?"rgb":"depth")<<"\",\"width\":"<<snap[i].image.cols<<",\"height\":"<<snap[i].image.rows<<",\"frames\":"<<snap[i].count<<",\"fps\":"<<snap[i].fps<<",\"live\":"<<(!snap[i].image.empty()&&t-snap[i].last<2?"true":"false");if(i>=2)out<<",\"depth_scale_mm\":"<<snap[i].scale<<",\"center_mm\":"<<centers[i-2]<<",\"valid_pct\":"<<valid[i-2];out<<"}";}
            out<<"]}";std::ofstream("rgbd_status.json")<<out.str()<<std::endl;history<<out.str()<<std::endl;std::cout<<out.str()<<std::endl;lastReport=t;
            if(temperature>=85){std::cerr<<"Stopped at 85 C thermal guard"<<std::endl;running=false;}
        }
        int key=cv::waitKey(15)&255;
        if(key=='s'||key=='S')for(int i=0;i<4;i++)if(!snap[i].image.empty()&&t-snap[i].last<2){cv::Mat save=snap[i].image;if(i>=2)snap[i].image.convertTo(save,CV_16U,snap[i].scale);cv::imwrite("capture_"+std::to_string(std::time(nullptr))+"_"+serials[i%2]+(i<2?"_rgb.png":"_depth_mm.png"),save);}
        if(key=='q'||key=='Q'||key==27)running=false;
    }
    for(auto &worker:workers)worker.join();cv::destroyAllWindows();
}catch(const ob::Error &e){std::cerr<<e.getMessage()<<std::endl;return 1;}
catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
