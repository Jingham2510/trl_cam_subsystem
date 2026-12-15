//!Controls the system when in autonomous mode - i.e. Robot moving and heightmap being generated
use rustgeomapping::backend::realsense::realsense_cam::RealsenseCam;
use rustgeomapping::depth_cam::{CamType, DepthCam};


use rustgeomapping::data_types::heightmap::Heightmap;
use rustgeomapping::data_types::unc_heightmap::UncHeightmap;
use rustgeomapping::data_types::pointcloud::PointCloud;
use rustgeomapping::data_types::intrinsic_info::IntrinsicInfo;
use rustgeomapping::computer_vision::{get_extrinsic_inv_from_aruco_4x4_250, get_extrinsic_inv_from_board};
use crate::config::config_manager::ConfigManager;
use anyhow::bail;
use nalgebra::{UnitQuaternion, Quaternion, Vector3, Matrix4, Translation3, matrix};

use std::cell::RefCell;
use std::io::{Read, stdin, Write};
use std::process::exit;
use std::net::UdpSocket;
use std::sync::mpsc;
use std::{any, fs};
use std::fs::File;


use std::time::{SystemTime, Duration, Instant};
use std::ops::{Index, Mul};
use std::{thread};

use std::sync::mpsc::{Receiver, Sender};




use std::sync::{Arc, Mutex};


use std::fs::OpenOptions;
use tracing::{info, error};

const SERIAL : bool = false;


pub struct SystemController{
    ///The camera objects that are plugged in 
    cameras : Vec<Arc<Mutex<CamType>>>,
    
    ///The current heightmap of the system
    global_hmap : Option<Heightmap>,

    ///A heightmap that also tracks the variance of each cell
    global_unc_hmap : Option<UncHeightmap>,

    //Current position (tcp mm from the base of the robot)
    curr_pos : [f32; 3],
    //Current orientation (tcp quartenion from the base of the robot)
    curr_ori : [f32; 4]
}


//Filepath for height map saving
const HMAP_FP : &str = "/home/trl/Desktop/global";

//Filepath for cam pos estimation log
const CAM_LOG_FP : &str = "../../out/cam_pos_log.txt";


//Heightmap size controllers - hmap size based on a resolution of 0.0010m over a space of 1m?
const HMAP_RES : f32 = 0.001;
const GLOBAL_AREA_WIDTH : f32 = 1.0;
const GLOBAL_AREA_HEIGHT : f32 = 1.0;


const GLOBAL_HMAP_WIDTH : usize = (GLOBAL_AREA_WIDTH / HMAP_RES) as usize;
const GLOBAL_HMAP_HEIGHT : usize = (GLOBAL_AREA_HEIGHT / HMAP_RES) as usize;


//CURRENT FIRING ORDER 
//BL->BR->FRONT- - DATE: 11/12/26 : JOE
const ZED_INDEX : usize = 1;


//CALIB POS TO WORLD TRANSFORM -----------------

///CALIBRATION POSITION - WITH NO TOOL (i.e. includes force sensor)
const CALIB_POS : [f32;3] = [33.25, 2444.61, 645.00];
const CALIB_ORI : [f32; 4] = [0.00074, -0.10362, 0.99462, 0.00000];


const FRONT_SPOKE_TRANSFORM : Matrix4<f32> = matrix![-0.9969553412886294, 0.06939275900748419, -0.035562515003885575, 0.20102184594280595;
-0.07729880158993419, -0.9394587186275484, 0.3338296141258962, -0.12484401180203517;
-0.010244156814123547, 0.33556215667445877, 0.9419623645662039, -0.629960845883777;
0.0, 0.0, 0.0, 1.0;];


const BACK_SPOKE_L_TRANSFORM : Matrix4<f32> = matrix![0.4061546551137977, -0.8633232176635991, 0.2995186437809203, -0.1326027785432021;
0.9133774742278682, 0.373520740185209, -0.1619377850429401, 0.2775142404911678;
0.02792822412026797, 0.3393453675747813, 0.9402471673996283, -0.6375125288569625;
0.0, 0.0, 0.0, 1.0;];



const BACK_SPOKE_R_TRANSFORM : Matrix4<f32> = matrix![0.5707233365187439, 0.760090144160619, -0.3107054005047255, 0.38761285303975884;
-0.8211123230750562, 0.5315100476237223, -0.20801832171545126, 0.38218056579424936;
0.007030366078466955, 0.3738449438268727, 0.9274645717912277, -0.6244349374702609;
0.0, 0.0, 0.0, 1.0;];





const T_WORLD_CALIB : [Matrix4<f32>; 3] = [BACK_SPOKE_L_TRANSFORM, BACK_SPOKE_R_TRANSFORM, FRONT_SPOKE_TRANSFORM];





///FORCE SENSOR TO CAMERA TRANSFORMS - DEFINED IN THE TCP FRAME -opencv calced

const FORCE_TO_FRONT_CAM : Matrix4<f32> = matrix![0.9646125841427662, -0.2469153767731111, 0.09249518488227859, -0.10120926549326688;
0.2636642405573323, 0.9058583419838595, -0.3315144529422178, 0.2939167633123313;
-0.001931518764991938, 0.34417068581046434, 0.9389051114271427, -0.06292266820853247;
0.0, 0.0, 0.0, 1.0;];

const FORCE_TO_BL_CAM: Matrix4<f32> = matrix![-0.21153978080366692, 0.9151088156463405, -0.3432590518309584, 0.31331609699518465;
-0.977356850173047, -0.19628274354621833, 0.07903589061807126, -0.025540783252947306;
0.0049506118166022794, 0.35220582066786116, 0.9359094781710036, -0.05598740297129742;
0.0, 0.0, 0.0, 1.0;];



const FORCE_TO_BR_CAM : Matrix4<f32> = matrix![-0.7181875496670679, -0.6485605047063249, 0.2521426485906152, -0.18200408285813194;
0.6957825868594428, -0.6743440832823482, 0.24727848504322436, -0.23692778402843562;
0.009655844157571813, 0.3530287935525478, 0.9355626305044665, -0.07366198677788639;
0.0, 0.0, 0.0, 1.0;];


const T_LC_CAM :[Matrix4<f32>; 3] = [FORCE_TO_BL_CAM,   FORCE_TO_BR_CAM, FORCE_TO_FRONT_CAM];


///TCP POINT TO FORCE SENSOR POINT TRANSFORM - DEFINED IN THE CURRENT TCP FRAME
/// MEASURE FROM THE FORCE SENSOR TO TCP DO NOT MATCH THE TCP SPECIFIED IN RAPID
const T_STCP_LC : Matrix4<f32> = matrix![1.0, 0.0, 0.0, 0.0;
                                                            0.0, 1.0, 0.0, 0.0;
                                                            0.0, 0.0, 1.0, 0.35;
                                                            0.0, 0.0, 0.0, 1.0];

const T_NOTOOL_LC: Matrix4<f32> =  matrix![1.0, 0.0, 0.0, 0.0;
                                                            0.0, 1.0, 0.0, 0.0;
                                                            0.0, 0.0, 1.0, 0.0;
                                                            0.0, 0.0, 0.0, 1.0];



///Hand-fine tuned last touches - calibed to the front pointcloud
const FRONT_FINE_TUNE : Matrix4<f32> = matrix![1.0, 0.0, 0.0, 0.0;
                                               0.0, 1.0, 0.0, 0.0;
                                               0.0, 0.0, 1.0, 0.0;
                                               0.0, 0.0, 0.0, 1.0];

const BL_FINE_TUNE : Matrix4<f32> = matrix![1.0, 0.0, 0.0, 0.0;
                                               0.0, 1.0, 0.0, 0.0;
                                               0.0, 0.0, 1.0, 0.0;
                                               0.0, 0.0, 0.0, 1.0];

const BR_FINE_TUNE : Matrix4<f32> = matrix![1.0, 0.0, 0.0, 0.0;
                                               0.0, 1.0, 0.0, 0.0;
                                               0.0, 0.0, 1.0, 0.0;
                                               0.0, 0.0, 0.0, 1.0];

const FINE_TUNES:[Matrix4<f32>; 3] = [BL_FINE_TUNE,  BR_FINE_TUNE, FRONT_FINE_TUNE] ;



//Default croppings for each camera
const FRONT_SPOKE_CROP : [f32;6] = [-0.3, 0.3, -0.3, 0.3, -1.0, 1.0];
const BACK_SPOKE_L_CROP : [f32;6] = [-0.3, 0.3, -0.3, 0.3, -1.0, 1.0];
const BACK_SPOKE_R_CROP : [f32;6] = [-0.3, 0.3, -0.3, 0.3, -1.0, 1.0];

const CROP_LIST : [[f32;6];3] = [BACK_SPOKE_L_CROP,  BACK_SPOKE_R_CROP, FRONT_SPOKE_CROP];


impl SystemController{

    ///Starts the system, taking control away from the user
    pub fn start_system_control(config : &mut ConfigManager) -> Result<Self, anyhow::Error>{

      

        println!(">Starting system control - no longer accepting typed user input");
        println!(">GLOBAL WIDTH:{} GLOBAL HEIGHT:{}", GLOBAL_HMAP_WIDTH, GLOBAL_HMAP_WIDTH);

        //Update the config - not required by the system as it won't be updated while the system is alive
        config.update();

        info!("Config updated");

        //Check to make sure there are cameras to connect to 
        let no_of_cams = config.no_of_cams();        
        if no_of_cams == 0{
            bail!(">No cameras to control")
        }else{
            println!(">{} cameras detected", no_of_cams);
        }

        //Create the cam_move log
        //Create the data file with the csv header
        let mut data_file = OpenOptions::new()
            .write(true)
            .truncate(true)
            .create(true)
            .open(CAM_LOG_FP)
            .unwrap();


        //If valid cameras - 
        println!(">Getting camera list...");
        let cam_list = config.cams();
        let mut connected_cams : Vec<Arc<Mutex<CamType>>> = vec![];

        let mut realsense_cnt = 0;
        let mut zed_cnt = 0;

    
        

        println!(">Iterating over camera list...");
        for cam in cam_list{
            if cam == "Realsense"{
                println!("Realsense cnt: {}", realsense_cnt);
                //Always connect to 0th camera because 
                connected_cams.push(Arc::new(Mutex::new(CamType::RealsenseCam(DepthCam::connect_realsense(0)?))));
                realsense_cnt += 1;
                println!(">Realsense camera connected");
            }
            if cam == "STEREOLABS"{
                connected_cams.push(Arc::new(Mutex::new(CamType::ZedCamera(DepthCam::connect_zed(zed_cnt)?))));
                zed_cnt += 1;
                println!(">Zed camera connected");
            }
        }

        

        info!("{} realsense cams detected", realsense_cnt);
        info!("{} zed cams detected", zed_cnt);

        /*
        let mut global_hmap = Heightmap::new(GLOBAL_HMAP_WIDTH, GLOBAL_HMAP_HEIGHT);
        global_hmap.set_lower_coord_bounds([0.0, 0.0]);
        global_hmap.set_upper_coord_bounds([1.0, 1.0]);
        global_hmap.set_all_cells(f32::NAN);

        info!("Global heightmap created");
        */

        let mut global_uncmap = UncHeightmap::new(GLOBAL_HMAP_WIDTH, GLOBAL_HMAP_HEIGHT);
        global_uncmap.hmap.set_lower_coord_bounds([0.0, 0.0]);
        global_uncmap.hmap.set_upper_coord_bounds([1.0, 1.0]);
        global_uncmap.hmap.set_all_cells(f32::NAN);


        Ok(SystemController{
            cameras : connected_cams,
            global_hmap : None,
            global_unc_hmap : Some(global_uncmap),
            curr_pos : [0.0, 0.0, 0.0],
            curr_ori : [0.0, 0.0, 0.0, 0.0]
        })
    }

    pub fn set_pos(&mut self, pos : [f32;3]){
        self.curr_pos = pos;
    }

    pub fn set_ori(&mut self, ori : [f32;4]){
        self.curr_ori = ori;
    }


    ///Fire all of the depth cameras the system controls
    pub fn fire_all_cams(&mut self) -> Result<Vec<PointCloud>, anyhow::Error>{

        info!("Cams firing");
    
        let mut pcl_vec : Vec<PointCloud> = vec![];

        for (i, cam) in self.cameras.iter_mut().enumerate(){  
            
            let mut cam = cam.lock().unwrap();

            pcl_vec.push(cam.take_pcl()?);
        }
     
        info!("Cams fired");

        Ok(pcl_vec)
    }

    ///Fire all of the cameras asynchronously in seperate tokio tasks
    pub fn async_fire_all(&mut self) -> Result<Vec<PointCloud>, anyhow::Error>{

        //println!("Asynchronously firing all");

        let results: Vec<Result<PointCloud, anyhow::Error>> = std::thread::scope(|s| {
            let handles: Vec<_> = self
                .cameras
                .iter()
                .map(|cam| {
                    s.spawn(move || -> Result<PointCloud, anyhow::Error> {
                        let mut cam = cam
                            .lock()
                            .map_err(|e| anyhow::anyhow!("Failed to get cam lock - {e}"))?;
                        //println!("Acquired cam lock");
                        cam.take_pcl()
                    })
                })
                .collect();

            handles
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|_| Err(anyhow::anyhow!("Thread panicked"))))
                .collect()
        });

        let mut pcls = Vec::new();
        for res in results {
            match res {
                Ok(pcl) => {
                    //println!("pcl captured");
                    pcls.push(pcl);
                }
                Err(e) => println!("Capture error! - {e}"),
            }
        }
        Ok(pcls)

    }

    ///Fire all depth cameras at the same time and get the uncertainty
    pub fn async_fire_all_kalman(&mut self) -> Result<(Vec<PointCloud>, Vec<Vec<f32>>) , anyhow::Error>{


        let results: Vec<Result<(PointCloud, Vec<f32>), anyhow::Error>> = std::thread::scope(|s| {
            let handles: Vec<_> = self
                .cameras
                .iter()
                .map(|cam| {
                    s.spawn(move || -> Result<(PointCloud, Vec<f32>), anyhow::Error> {
                        let mut cam = cam
                            .lock()
                            .map_err(|e| anyhow::anyhow!("Failed to get cam lock - {e}"))?;
                        //println!("Acquired cam lock");
                        cam.take_pcl_w_uncertainty()
                    })
                })
                .collect();

            handles
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|_| Err(anyhow::anyhow!("Thread panicked"))))
                .collect()
        });

        let mut pcls: Vec<PointCloud> = Vec::new();
        let mut uncs : Vec<Vec<f32>> = Vec::new();
        for res in results {
            match res {
                Ok((pcl, unc)) => {
                    //println!("pcl captured");
                    pcls.push(pcl);
                    uncs.push(unc);
                }
                Err(e) => println!("Capture error! - {e}"),
            }
        }

        Ok((pcls, uncs))


    }

    ///Fire all the cameras and perform the workplace transform on each of them
    pub fn fire_and_transform(&mut self) -> Result<Vec<PointCloud>, anyhow::Error>{



        let mut pcl_vec = self.fire_all_cams()?;

        self.standard_crop(&mut pcl_vec);        

        self.workspace_transform(&mut pcl_vec);     

     
        Ok(pcl_vec)


    }

    ///Performs the default crop on a list of pointclouds
    fn standard_crop(&self, pcl_list : &mut Vec<PointCloud>){

        for (i ,pcl) in pcl_list.iter_mut().enumerate(){
            let crop = CROP_LIST[i];
            pcl.crop(crop[0], crop[1], crop[2], crop[3], crop[4], crop[5]);
        }

        info!("Pointclouds cropped")

    }

    ///Performs the combined default-workplace transform on a set of pointclouds
    fn workspace_transform(&self, pcl_list : &mut Vec<PointCloud>){

        for (i ,pcl) in pcl_list.iter_mut().enumerate(){  

            //Decimate the zed pointcloud as it is 10x bigger than the realsense?
            //if i == ZED_INDEX{
            //    pcl.decimation_filter(10);
           // }
    

            // Positions in metres
            let calib_pos_m = Vector3::new(CALIB_POS[0], CALIB_POS[1], CALIB_POS[2]) / 1000.0;
            //Create the original quaternion
            let q_calib = UnitQuaternion::from_quaternion(
                Quaternion::new(CALIB_ORI[0], CALIB_ORI[1], CALIB_ORI[2], CALIB_ORI[3])
            );

            let tcp_at_calib = Translation3::from(calib_pos_m).to_homogeneous() * q_calib.to_homogeneous();
        
            let cam_at_calib =   tcp_at_calib *  T_STCP_LC   *  T_LC_CAM[i];


        
            //Calculate the cameras current position
            let curr_pos_m = Vector3::new(self.curr_pos[0], self.curr_pos[1], self.curr_pos[2]) / 1000.0;
            let q_curr = UnitQuaternion::from_quaternion(
                Quaternion::new(self.curr_ori[0], self.curr_ori[1], self.curr_ori[2], self.curr_ori[3])
            );


            let tcp_at_curr = Translation3::from(curr_pos_m).to_homogeneous() * q_curr.to_homogeneous();
            let cam_at_curr = tcp_at_curr *  T_STCP_LC   *  T_LC_CAM[i];

            //Calculate the transformation from the calibration frame to the current camera frame
            let T_calib_curr= cam_at_calib.try_inverse().unwrap() * cam_at_curr;
            


            //println!("cam delta to calibration cam pos: {}", T_calib_curr);

            //--------------------
        
            //The point is transformed from the current camera space -> calibration camera space -> world space
            //The camera space is calculated by doing a rigid transformation from the tcp position/orientation to the position of the camera
        

            let T_world_curr =   /*FINE_TUNES[i]*/ T_WORLD_CALIB[i] * T_calib_curr;

            //println!("Final transform: {}", T_world_curr);

            pcl.transform_with(&T_world_curr);       

            
            

        }

        eprintln!("PCLS transformed");  

        info!("Pointclouds transformed")

    }


    ///Runs the autonomous mapping control loop
    pub fn auto_map_start(&mut self) -> Result<(), anyhow::Error>{
        println!(">automapping start - WARNING - DO NOT TYPE");

        info!("Auto mapping started");

        const PCL_DEBUG :bool = false;
        let mut pcl_cnt = 0;

        const HMAP_DEBUG : bool = false;
        let mut hmap_cnt = 0;


        //Create a new network listener
        let mut stream = UdpSocket::bind("0.0.0.0:8080")?;
        stream.connect("192.168.55.100:8080")?;

        info!("Output socket connected");

        let mut buf : [u8; 10] = [0;10]; 

        loop{
            let n = stream.recv(buf.as_mut_slice())?;

            let inp = str::from_utf8(&buf[..n])?;

            if inp == "CONNECT?"{
                stream.send(b"YES");
                break;
             }
        }


        //Make sure that at least one map exists (but not both)
        assert!(!self.global_hmap.is_none() ^ !self.global_unc_hmap.is_none());

       
        
        //Do until main system instructs to stop
        loop{           
            
                let mut buf : [u8;1024] = [0; 1024];
                let n = stream.recv(buf.as_mut_slice())?;
                let inp = str::from_utf8(&buf[..n])?;


                match inp{
                    //Close the connection
                    "QUIT!" | "CLOSE!" => {
                        println!(">Closing auto system");
                        break;
                    }

                    "GLOBAL_SIZE?" =>{       
                        if let Some(ref hmap) = self.global_hmap{
                            let size = format!("{},{}", hmap.width(), hmap.height());
                            stream.send(&size.into_bytes())?;
                        }else if let Some(ref uncmap) = self.global_unc_hmap{
                            let size = format!("{},{}", uncmap.hmap.width(), uncmap.hmap.height());
                            stream.send(&size.into_bytes())?;
                        }              

                        
                    }

                    "CLOSE?" =>{
                        println!("GRACEFULLY EXITING");
                        exit(1)
                    }

                    //Assume other messages are position/orientation instructions
                    _ => {
                                eprintln!("received pose: {inp:?}");
                            if let Err(e) = self.parse_pos_ori(inp){
                                eprintln!("pose parse failed: {e:?}");
                            }else{

                               
                                self.send_global(&mut stream, HMAP_DEBUG, hmap_cnt)?;

                                //self.send_local(&mut stream, HMAP_DEBUG);

                                hmap_cnt += 1;

                                self.log_cam_pos_est();
                                

                            };  
                    }     
            
                    
                }
            }

            Ok(())
        }

    ///Create a local heightmap 
    fn hmap_create(&mut self) -> Result<Heightmap, anyhow::Error>{
         
        //eprintln!("Firing cams: {:#?}", Instant::now());
        //Fire all the cameras
        let mut pcl_list = self.async_fire_all()?;
        eprintln!("Cams fired: {:#?}", Instant::now());

        //Crop the point cloud
        self.standard_crop(&mut pcl_list);

        //Go through each point cloud and transform it to the work space
        self.workspace_transform(&mut pcl_list);    
        eprintln!("PCLS transformed: {:#?}", Instant::now());


        let local_hmap = Heightmap::create_from_pcl_list_with_res(pcl_list, HMAP_RES)?;
        eprintln!("Heightmap created {:#?}", Instant::now());

        Ok(local_hmap)
    }


    //Capture a regular heightmap and send it as part of the global heightmap
    fn hmap_create_and_place(&mut self, hmap_debug : bool, hmap_cnt: i32) -> Result<(), anyhow::Error>{
       
       let local_hmap = self.hmap_create()?;

        if hmap_debug{
            let fp = format!("../../out/hmap_{}", hmap_cnt);
            local_hmap.save_to_file(&fp);
        }

        //Slot the heightmap into the global heightmap
        self.global_hmap.as_mut().unwrap().update_section(local_hmap)?;
        eprintln!("Heightmap updated {:#?}", Instant::now());


        info!("Local heightmap created");

        Ok(())

    }

    ///Create the local uncertainty map
    fn uncmap_create(&mut self) -> Result<UncHeightmap, anyhow::Error>{

        //eprintln!("Firing cams with variance: {:#?}", Instant::now());
        let mut pcl_unc_list = self.async_fire_all_kalman()?;

        //Crop the point cloud
        self.standard_crop(&mut pcl_unc_list.0);

        //Go through each point cloud and transform it to the work space
        self.workspace_transform(&mut pcl_unc_list.0);  
        eprintln!("PCLS transformed: {:#?}", Instant::now());


        //Create the local map with variance
        let local_hmap = UncHeightmap::create_from_list(pcl_unc_list.0, pcl_unc_list.1, HMAP_RES)?;
        eprintln!("Unc map created: {:#?}", Instant::now());

        Ok(local_hmap)
        
    }

    ///Create the locla uncertainty map and insert it into the global map
    fn uncmap_create_and_place(&mut self, hmap_debug : bool) -> Result<(),anyhow::Error>{


      let local_hmap = self.uncmap_create();


        //To calculate the tool point in the world space
        // Transform TCP -> Calibrated space ->  workspace
        let [x_centre, y_centre] = {

            //Hand tuned to manual top-left corner
            //----based on manual corner setting
            //const X_OFFSET : f32 = -51.29;
            //const Y_OFFSET : f32 = 2556.46;

            //Hand tuned
            const X_OFFSET : f32 = -75.0;
            const Y_OFFSET : f32 = 2600.0;

            [self.curr_pos[0] - X_OFFSET, Y_OFFSET - self.curr_pos[1]]

            
        };

        if let Err(e) = local_hmap{
            eprintln!("unc map error : {}", e);
        }else{
            println!("Uncertainty map created");
            //Update the global uncertainty map
            if let Err(e) = self.global_unc_hmap.as_mut().unwrap().kalman_update_section(local_hmap?, x_centre, y_centre){
                eprintln!("map fitting error: {}", e);
            }else{
                eprintln!("Unc map fit: {:#?}", Instant::now());
            }
        }

        Ok(())
    }



    ///Send the host machine the local heightmap change
    fn send_local(&mut self, stream : &UdpSocket, hmap_debug : bool) -> Result<(), anyhow::Error>{

        eprintln!("Sending local map");


        //Create a heightmap based on the type of mapping we want to do
        let local_map : Option<Heightmap> = if self.global_hmap.is_some(){
                Option::from(self.hmap_create()?)
        }else{
                let uncmap = self.uncmap_create()?;
                Option::from(uncmap.hmap)
        };


        if local_map.is_none(){
            bail!("No map created")
        }

        eprintln!("Map ready");       

        
        //Send the bounds of the local map
        let local_map = local_map.unwrap();
        let bnds_str = format!("{},{},{},{}", local_map.lower_coord_bounds()[0], local_map.lower_coord_bounds()[1], local_map.upper_coord_bounds()[0], local_map.upper_coord_bounds()[1]);
        //eprintln!("Sending local bounds");
        stream.send(&bnds_str.into_bytes());
        //eprintln!("Sent local bounds");

        //Send the width and height of the local map
        let size = format!("{},{}", local_map.width(), local_map.height());
        stream.send(&size.into_bytes())?;
        //eprintln!("Sent local map size");
          


        let flattened_cells = local_map.get_flattened_cells()?;  

                                    
        //Turn the list of floats into a list of bytes
        let bytes : Vec<u8> = flattened_cells.into_iter().flat_map(|i| i.to_be_bytes()).collect();
        eprintln!("Local map flattened into bytes: {:#?}", Instant::now());

        //Tell the main system how many pckets there will be 
        const PACKET_SIZE : usize = 512;
        let no_of_packets = bytes.len().div_ceil(PACKET_SIZE);

        stream.send(no_of_packets.to_string().as_bytes())?;
        info!("Number of packets communicated to host pc");

        for chunk in bytes.chunks(PACKET_SIZE) {
            stream.send(chunk)?;

            // Wait for packet confirmation
            let mut ack = [0u8; 10];
            loop {
                let n = stream.recv(&mut ack)?;
                if &ack[..n] == b"NEXT" {
                    break;
                }
            }
        }                            
        
        eprintln!("Map sent: {:#?}", Instant::now());
        info!("Packets sent");

        Ok(())

    }

    fn send_global(&mut self, stream : &mut UdpSocket, hmap_debug : bool, hmap_cnt : i32) -> Result<(), anyhow::Error>{
         //Only fire all cameras if the main system has sent a pos string - stops the and doesnt risk file being read while incomplete                      
        eprintln!("Building map...");

        //Create a heightmap based on the type of mapping we want to do
        if let Some(ref hmap) = self.global_hmap{
        self.hmap_create_and_place(hmap_debug, hmap_cnt)?;
        info!("Global heightmap updated")
        }

        if let Some(ref uncmap) = self.global_unc_hmap{
            self.uncmap_create_and_place(hmap_debug)?;
            info!("Global uncmap updated")
        }      

        eprintln!("Map ready");
        
        let hmap_to_send = if self.global_hmap.is_some(){
            self.global_hmap.as_ref().unwrap().clone()
        }else if self.global_unc_hmap.is_some(){
            self.global_unc_hmap.as_ref().unwrap().hmap.clone()

        }else{
            panic!("Neither heightmap initialised")
        };

        if true{
            //Save the uncertainty map variance map locally
            let var_fp = format!("../../out/varmap_{}.txt", hmap_cnt);
            let mut file = File::create(var_fp)?;

            let mut mat_string = String::from("");

            //Iterate thorugh each row
            for row in &self.global_unc_hmap.as_ref().unwrap().variance {
                let mut row_string = String::new();

                for cell in row {
                    row_string.push_str(&format!("{},", cell));
                }

                row_string.push('\n');

                mat_string.push_str(&row_string);
            }

            file.write_all(mat_string.as_bytes())?;
        }

        let flattened_cells = hmap_to_send.get_flattened_cells()?;  
                                    
        //Turn the list of floats into a list of bytes
        let bytes : Vec<u8> = flattened_cells.into_iter().flat_map(|i| i.to_be_bytes()).collect();
        eprintln!("Map flattened into bytes: {:#?}", Instant::now());

        //Tell the main system how many pckets there will be 
        const PACKET_SIZE : usize = 512;
        let no_of_packets = bytes.len().div_ceil(PACKET_SIZE);

        stream.send(no_of_packets.to_string().as_bytes())?;
        info!("Number of packets communicated to host pc");

        for chunk in bytes.chunks(PACKET_SIZE) {
            stream.send(chunk)?;

            // Wait for packet confirmation
            let mut ack = [0u8; 10];
            loop {
                let n = stream.recv(&mut ack)?;
                if &ack[..n] == b"NEXT" {
                    break;
                }
            }
        }                            
        
        eprintln!("Map sent: {:#?}", Instant::now());
        info!("Packets sent");

        Ok(())
    }

    
    ///A loop that constantly saves pointclouds - without transforming them
    pub fn pcl_save_loop(&mut self) -> Result<(), anyhow::Error>{


        const POINTCLOUD_LIMIT : usize = 1000;

        println!("Please provide a test name");

        //Get the user filepath
        let mut inp= String::new();
        stdin().read_line(&mut inp).expect("Did not enter a correct string");

        let base_fp = format!("../../out/{}", inp.strip_suffix("\n").unwrap());

        let mut total = 0;

        //Maximum 1000 pointclouds
        for i in 0..POINTCLOUD_LIMIT{

            //Take the pointclodus asynchronously
            let pcls = self.async_fire_all()?;


            //Save each pointcloud with a unique name
            for (j, pcl) in pcls.iter().enumerate(){
                let fp = format!("{}_{}_{}", base_fp, total, j);
                pcl.save_to_file(&fp);
            }

            total += 1;

            println!("{} pcl set saved", total);
        }

        Ok(())

    }



    
    ///Calculate inverse extrinsic matrices based on aruco tag captures
    /// Assumes that the cameras are already in the correct position
    /// Also predefined for the board used in the TRL lab
    pub fn calc_calib_mats(&mut self, delete_calib_imgs : bool, pre_def : bool) -> Result<(), anyhow::Error>{
        
        //For each camera get the intrinsic matrix
        let intrinsics = self.get_all_intrinsics()?;

        //println!("intrinsics: {:?}", intrinsics);

        //Setup the filepath
        let fp = "temp_aruco_calibration";
        //For each camera take a colour image
        let img_filepaths = self.fire_all_cams_image(fp)?; 

        if !pre_def{

        //ARUCO BOARD SETUP-----------------------------
        //Center to center distance
        const BOARD_SIZE : f32 = 0.797;
        //Board to sand distance
        const BOARD_THICKNESS : f32 = 0.0185;
        const MARKER_COORDS : [[f32; 3]; 4] = [[0.0, 0.0, BOARD_THICKNESS], [BOARD_SIZE, 0.0, BOARD_THICKNESS],  [BOARD_SIZE, BOARD_SIZE, BOARD_THICKNESS], [0.0, BOARD_SIZE, BOARD_THICKNESS]];
        const MARKER_IDS : [i32;4] = [1, 3, 2, 0];
        //For each image calculate the inverse extrinsics 
        for (i, image) in img_filepaths.iter().enumerate(){
            println!(">----------CAM: {}-------------", i);

            if let Ok(extrinsic_inv) = get_extrinsic_inv_from_aruco_4x4_250(&image, MARKER_IDS.to_vec(), MARKER_COORDS.to_vec(), &intrinsics[i]){
                println!(">-----extrinsics-----");
                println!(">{}", extrinsic_inv.try_inverse().unwrap());
                
                println!(">-----inverse extrinsics-----");
                println!(">{}", extrinsic_inv);
            }else{
                println!(">Failed to calc extrinsics for cam");
            };


              //If delete is true - delete the images
            if delete_calib_imgs{
                fs::remove_file(image)?;
            }

        }
    }else{

        println!("Predefined board -- (calib.io)");

         for (i, image) in img_filepaths.iter().enumerate(){
            println!(">----------CAM: {}-------------", i);

            match get_extrinsic_inv_from_board(&image, &intrinsics[i]){
                Ok(extrinsic_inv)  =>{                    
                    println!(">-----extrinsics-----");
                    println!(">{}", extrinsic_inv.try_inverse().unwrap());
                    
                    println!(">-----inverse extrinsics-----");
                    println!(">{}", extrinsic_inv);
                }
                Err(e) =>{
                    println!("Error - {e}");
                    println!(">Failed to calc extrinsics for cam");
                }
            }

        

              //If delete is true - delete the images
            if delete_calib_imgs{
                fs::remove_file(image)?;
            }
        }
    }
        
      


        Ok(())
    }

    ///Get each connected cameras intrinsic matrix
    pub fn get_all_intrinsics(&self) -> Result<Vec<IntrinsicInfo>, anyhow::Error>{

        //Request the intrinsic matrix info from the camera
        let mut intrinsics : Vec<IntrinsicInfo> = vec![];

        for cam in self.cameras.iter(){
            let cam = cam.lock().unwrap();
            intrinsics.push(cam.get_intrinsics()?)
        }

        Ok(intrinsics)
    }

    ///Get every camera to take an rgbd image
    pub fn fire_all_cams_image(&mut self, base_filepath : &str) -> Result<Vec<String>, anyhow::Error>{
        
        let mut filepaths : Vec<String> = vec![];
        
        //Create each image and label it according to its number in the id
        for (i, cam) in self.cameras.iter_mut().enumerate(){

            let mut cam = cam.lock().unwrap();

            println!("Cam {} firing", i);   
            let img_fp = format!("{}_{}", base_filepath, i);
            println!("{}", img_fp);                     
            filepaths.push(cam.get_colour_image(&img_fp)?);

            


        }
        Ok(filepaths)
    }

    
    ///Parse a position/ori message through std in
    /// To minimise computation it is formated minimally and minimal error checking is done
    /// x,y,z,qw,qx,qy,qz
    /// 1.0,2.0,3.0,4.0,5.0,6.0,7.0
    fn parse_pos_ori(&mut self, pos_ori_str : &str) -> Result<(), anyhow::Error>{


        let tokens : Vec<&str> = pos_ori_str.split(",").collect();

        if tokens.len() != 7{
            println!("{:?}", tokens);
            bail!("Invalid pos/ori string")
        }

        self.curr_pos = [tokens[0].parse()?, tokens[1].parse()?, tokens[2].parse()?];
        self.curr_ori = [tokens[3].parse()?, tokens[4].parse()?, tokens[5].parse()?, tokens[6].parse()?];    


        Ok(())
    }  



    ///Get the estimated position from every single camera
    pub fn get_pos(&mut self) -> Result<Vec<[f32;3]>, anyhow::Error>{

        let mut pos_vec : Vec<[f32;3]> = vec![];

        for cam in self.cameras.iter_mut(){

            let mut cam = cam.lock().unwrap();

            //Check that the cameras imu is on
            if cam.imu_enabled(){
                pos_vec.push(cam.get_pos()?);
            } 
        }
        return Ok(pos_vec)
    }

    ///Log the camera reported position
    pub fn log_cam_pos_est(&mut self) -> Result<(), anyhow::Error>{

        let pos_ests = self.get_pos()?;

        //Create the data file with the csv header
        let mut data_file = OpenOptions::new()
            .append(true)
            .open(CAM_LOG_FP)
            .unwrap();

        data_file.write_all(format!("{:?}\n", pos_ests).as_bytes());


        Ok(())
    }


    ///Reset all connected hardware
    pub fn reset_hardware() -> Result<(), anyhow::Error>{
        
        
        RealsenseCam::reset_all();
        info!("Cameras reset");
        Ok(())
    }


    //Close the system - attempt to disconnect safely - consume self as well
    pub fn close(mut self) -> Result<(), anyhow::Error>{
        
        //Drop the camera resources and hope that the system handles that properly
        for cam in self.cameras{
            drop(cam);
        }

        Ok(())
    }





}
