fn main() {
    println!("cargo:rerun-if-changed=native-catch/catch.cpp");
    println!("cargo:rerun-if-changed=native-catch/frozen.inc");
    println!("cargo:rerun-if-changed=native-catch/r83_data.inc");
    cc::Build::new()
        .cpp(true)
        .std("c++17")
        .opt_level(3)
        .file("native-catch/catch.cpp")
        .compile("duck1_catch");
}
