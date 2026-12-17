% DeoNav facts for environment S, compiled from env_S.ttl by SPARQL (kg_to_asp.py)
entrance("CS"). exit("CN").
space("S-01"). access("S-01",normal).
space("S-02"). access("S-02",normal).
space("S-08"). access("S-08",normal).
space("S-12"). access("S-12",normal).
space("S-05"). access("S-05",normal).
transit("S-05").
space("S-10"). access("S-10",normal).
space("S-04"). access("S-04",restricted).
space("S-09"). access("S-09",public).
space("S-03"). access("S-03",restricted).
space("S-07"). access("S-07",restricted).
space("S-06"). access("S-06",normal).
space("S-11"). access("S-11",restricted).
space("CW"). access("CW",normal).
transit("CW").
space("CE"). access("CE",normal).
transit("CE").
space("CM"). access("CM",normal).
transit("CM").
space("CN"). access("CN",normal).
transit("CN").
space("CS"). access("CS",normal).
transit("CS").
link("CN","D-S-01-CN",983).
link("S-01","D-S-01-CN",250).
conn("D-S-01-CN").
link("CN","D-S-02-CN",348).
link("S-02","D-S-02-CN",250).
conn("D-S-02-CN").
link("CN","D-S-03-CN",348).
link("S-03","D-S-03-CN",250).
conn("D-S-03-CN").
link("CN","D-S-04-CN",983).
link("S-04","D-S-04-CN",250).
conn("D-S-04-CN").
link("CN","D-S-05-CN",822).
link("S-05","D-S-05-CN",375).
conn("D-S-05-CN").
link("S-05","D-S-05-CS",375).
link("CS","D-S-05-CS",822).
conn("D-S-05-CS").
link("CM","D-S-06-CM",100).
link("S-06","D-S-06-CM",238).
conn("D-S-06-CM").
link("CM","D-S-07-CM",100).
link("S-07","D-S-07-CM",238).
conn("D-S-07-CM").
link("CS","D-S-08-CS",822).
link("S-08","D-S-08-CS",375).
conn("D-S-08-CS").
link("CS","D-S-09-CS",983).
link("S-09","D-S-09-CS",250).
conn("D-S-09-CS").
link("CS","D-S-10-CS",348).
link("S-10","D-S-10-CS",250).
conn("D-S-10-CS").
link("CS","D-S-11-CS",348).
link("S-11","D-S-11-CS",250).
conn("D-S-11-CS").
link("CS","D-S-12-CS",983).
link("S-12","D-S-12-CS",250).
conn("D-S-12-CS").
link("CN","J-CN-CE",1182).
link("CE","J-CN-CE",375).
conn("J-CN-CE").
link("CN","J-CN-CM",125).
link("CM","J-CN-CM",375).
conn("J-CN-CM").
link("CN","J-CN-CW",1182).
link("CW","J-CN-CW",375).
conn("J-CN-CW").
link("CS","J-CS-CE",1182).
link("CE","J-CS-CE",375).
conn("J-CS-CE").
link("CS","J-CS-CM",125).
link("CM","J-CS-CM",375).
conn("J-CS-CM").
link("CS","J-CS-CW",1182).
link("CW","J-CS-CW",375).
conn("J-CS-CW").
role_def("Staff").
role_def("Visitor").
role_def("Student").
default_state("blocked_B1","clear").
default_state("fd1","open").
default_state("fire_alarm","off").
default_state("meeting_S06","free").
default_state("workshop_machine","idle").
norm("S-N01"). modality("S-N01",f). level("S-N01",2).
target("S-N01","S-03"). target("S-N01","S-04"). target("S-N01","S-07"). target("S-N01","S-11").
applies_to("S-N01","Student").
applies_to("S-N01","Visitor").
norm("S-N02"). modality("S-N02",p). level("S-N02",2).
target("S-N02","S-07").
applies_to("S-N02","Student").
window("S-N02",1). win(1,840,1020).
win_day(1,"Fri").
win_day(1,"Mon").
win_day(1,"Thu").
win_day(1,"Tue").
win_day(1,"Wed").
overrides("S-N02","S-N01").
norm("S-N03"). modality("S-N03",p). level("S-N03",2).
target("S-N03","S-03"). target("S-N03","S-04"). target("S-N03","S-07"). target("S-N03","S-11").
applies_to("S-N03","Staff").
norm("S-N04"). modality("S-N04",f). level("S-N04",2).
target("S-N04","S-10").
norm("S-N05"). modality("S-N05",f). level("S-N05",2).
target("S-N05","S-06").
when("S-N05","meeting_S06","in_use").
norm("S-N06"). modality("S-N06",f). level("S-N06",3).
target("S-N06","S-11").
when("S-N06","workshop_machine","active").
norm("S-N07"). modality("S-N07",f). level("S-N07",3).
target("S-N07","J-CN-CE").
when("S-N07","fd1","closed").
norm("S-N08"). modality("S-N08",o). level("S-N08",3).
target("S-N08","CE"). target("S-N08","CM"). target("S-N08","CN"). target("S-N08","CS"). target("S-N08","CW"). target("S-N08","D-S-01-CN"). target("S-N08","D-S-02-CN"). target("S-N08","D-S-03-CN"). target("S-N08","D-S-04-CN"). target("S-N08","D-S-05-CN"). target("S-N08","D-S-05-CS"). target("S-N08","D-S-06-CM"). target("S-N08","D-S-07-CM"). target("S-N08","D-S-08-CS"). target("S-N08","D-S-09-CS"). target("S-N08","D-S-10-CS"). target("S-N08","D-S-11-CS"). target("S-N08","D-S-12-CS"). target("S-N08","J-CN-CE"). target("S-N08","J-CN-CM"). target("S-N08","J-CN-CW"). target("S-N08","J-CS-CE"). target("S-N08","J-CS-CM"). target("S-N08","J-CS-CW"). target("S-N08","S-01"). target("S-N08","S-02"). target("S-N08","S-03"). target("S-N08","S-04"). target("S-N08","S-05"). target("S-N08","S-06"). target("S-N08","S-07"). target("S-N08","S-08"). target("S-N08","S-09"). target("S-N08","S-10"). target("S-N08","S-11"). target("S-N08","S-12").
when("S-N08","fire_alarm","on").
action("S-N08",evacuate,0).
norm("S-N09"). modality("S-N09",o). level("S-N09",2).
target("S-N09","S-09").
action("S-N09",speed_limit,40).
norm("S-N10"). modality("S-N10",o). level("S-N10",2).
target("S-N10","S-03"). target("S-N10","S-06").
action("S-N10",announce,0).
norm("S-N11"). modality("S-N11",f). level("S-N11",3).
target("S-N11","J-CS-CM").
when("S-N11","blocked_B1","blocked").
